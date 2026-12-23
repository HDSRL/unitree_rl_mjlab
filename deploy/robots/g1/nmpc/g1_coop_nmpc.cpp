// g1_coop_nmpc: the coordinator. Runs the advisor's centralized kinematic CBF-NMPC for two
// G1s carrying one box (main_g1_coop_nmpc.m) and sends each robot its commands.
//
//   ./g1_coop_nmpc [--scenario NAME] [--mumps]
//       Two-G1 simulation (unitree_mujoco_multi with scene_two_g1_coop.xml): measures the
//       pelvis and box poses from the simulator ("sim mocap"), runs the NMPC at 10 Hz and
//       writes each robot's command to shared memory for its g1_ctrl (state CoopNMPC).
//   ./g1_coop_nmpc --ideal [--scenario NAME] [--mumps]
//       The loop of main_g1_coop_nmpc.m: ideal WBC tracking (plant = Fd) plus projection onto
//       the grasp manifold, no robots. A quick check of a scenario. (With the advisor's own
//       parameters it matched his MATLAB run exactly: git history up to b760417.)
//
// IPOPT uses MA57 (--mumps: MUMPS, what the MATLAB run used).
// --scenario: nmpc/scenarios/NAME.yaml (obstacles, payload waypoints, run length), or a path to
// a .yaml file. Default: advisor (the path of g1_params.m). In the sim, start the matching
// scene: src/assets/robots/unitree_g1/xmls/scene_two_g1_coop_NAME.xml.
// Run from deploy/robots/g1/build (the .so files are there). Logs go to
// deploy/robots/g1/log/coop_nmpc/. Plot a log with nmpc/matlab/plot_coop_nmpc_log.m.
// Procedure and phases: doc/coop_nmpc.md.

#include <algorithm>
#include <array>
#include <deque>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <csignal>
#include <cstdlib>
#include <thread>
#include <unistd.h>

#include "CoopLog.hpp"
#include "CoopNMPC.hpp"
#include "CoopScenario.hpp"
#include "MocapConfig.hpp"
#include "MocapReceiver.hpp"
#include <yaml-cpp/yaml.h>
#include "IPC_coop_nmpc.hpp"            // coordinator <-> g1_ctrl
#include "IPC_sim_structs_multi_g1.hpp"  // simulator ground truth (sim only)

// deploy/robots/g1/log/coop_nmpc/<prefix>_<date>_<time>.csv, folder created if needed.
static std::string logPath(const std::string& prefix)
{
    const std::filesystem::path dir = std::filesystem::path(LOG_DIR) / "coop_nmpc";
    std::filesystem::create_directories(dir);
    const std::time_t now = std::time(nullptr);
    std::tm local{};
    localtime_r(&now, &local);
    std::ostringstream name;
    name << prefix << "_" << std::put_time(&local, "%Y-%m-%d_%H-%M-%S") << ".csv";
    return (dir / name.str()).string();
}

// ---------------------------------------------------------------------------- --ideal
// main_g1_coop_nmpc.m line by line, with the same printout every 20 steps.
static int runIdeal(CoopNMPC& nmpc, CoopScenario& scen)
{
    const CoopNMPCParams& P = nmpc.params();
    const int nsim = static_cast<int>(std::lround(scen.tsim() / P.Ts));
    const int nh = nmpc.numBarriers();

    double x[COOP_NX];
    nmpc.initialState(x);
    nmpc.reset();

    CoopLog log;
    const std::string path = logPath("ideal_" + scen.name());
    log.open(path, nh, {});
    scen.writeObstacleFile(path.substr(0, path.size() - 4) + "_obstacles.csv");
    scen.writeLayoutFile(path.substr(0, path.size() - 4) + "_layout.csv", nmpc.params());
    scen.resetSlots();
    std::vector<double> obs;

    std::vector<double> h(nh);
    std::vector<double> ref;
    double ref0[COOP_NREF];
    int solved = 0;
    std::vector<double> times;
    double minH = 1e9;
    double maxG = 0.0;

    for (int k = 0; k < nsim; k++) {
        const double t = k * P.Ts;
        scen.referenceHorizon(t, P.Ts, P.N, ref);
        scen.updateSlots(x, obs);                  // nearest obstacles to the formation
        const bool ok = nmpc.solve(x, ref, obs);
        if (ok) {
            solved++;
        } else {
            std::cout << "NLP failed at t = " << t << " s: " << nmpc.lastStatus() << std::endl;
        }
        times.push_back(nmpc.lastSolveMs());

        double u0[COOP_NU];
        nmpc.firstInput(u0);            // u1*, u2*, uo* (uo is not applied)

        // plant: ideal task-space tracking over one interval
        double xp[COOP_NX];
        nmpc.model(x, u0, xp);
        const double gres = nmpc.graspResidualInf(xp);
        maxG = std::max(maxG, gres);

        // log the state the solve started from, with its input
        nmpc.barriers(x, obs, h.data());
        scen.reference(t, ref0);
        log.write(t, ok ? 1 : 0, nmpc.lastSolveMs(), nmpc.lastIterations(), x, u0, h.data(), gres, ref0, nullptr);

        // measurement (no noise) and reconciliation
        for (int i = 0; i < COOP_NX; i++) x[i] = xp[i];
        nmpc.projectToGrasp(x);

        nmpc.barriers(x, obs, h.data());
        for (double v : h) minH = std::min(minH, v);
        if ((k + 1) % 20 == 0) {
            double hmin = 1e9;
            for (double v : h) hmin = std::min(hmin, v);
            std::printf("t = %5.1f s | solve %.0f ms | min h = %+.3f | grasp res = %.1e\n",
                        t + P.Ts, nmpc.lastSolveMs(), hmin, gres);
        }
    }
    // final row: the last state, no input
    scen.reference(nsim * P.Ts, ref0);
    log.write(nsim * P.Ts, -1, 0.0, 0, x, nullptr, h.data(), 0.0, ref0, nullptr);
    log.close();

    std::vector<double> sorted = times;
    std::sort(sorted.begin(), sorted.end());
    double mean = 0.0;
    for (double v : times) mean += v;
    mean /= times.size();
    std::printf("\nSolved %d/%d NLPs | median %.0f ms, mean %.0f ms, max %.0f ms\n",
                solved, nsim, sorted[sorted.size() / 2], mean, sorted.back());
    std::printf("min_j,k h_j = %.4f | max model grasp residual = %.2e\n", minH, maxG);
    std::printf("final payload position (%.4f, %.4f, %.4f), goal (%.2f, %.2f, %.2f), bases (%.2f, %.2f) (%.2f, %.2f)\n",
                x[54], x[55], x[56], ref0[0], ref0[1], ref0[2], x[0], x[1], x[3], x[4]);
    std::cout << "Log: " << path << std::endl;
    return 0;
}

// ---------------------------------------------------------------------------- sim mode

// Ctrl+C: stop the loop, command "stand still", close the log.
static volatile std::sig_atomic_t g_stop = 0;
static void onSigint(int) { g_stop = 1; }

static double wrapToPi(double a)
{
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

// Yaw of a quaternion (w x y z).
static double quatYaw(const double q[4])
{
    return std::atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}

static Eigen::Matrix3d quatToRot(const double q[4])
{
    return Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized().toRotationMatrix();
}

static Eigen::Matrix3d rotZ(double a)
{
    return Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

// x stores rotations column after column (MATLAB R(:)).
static Eigen::Matrix3d stateRot(const double* v)
{
    Eigen::Matrix3d R;
    for (int col = 0; col < 3; col++)
        for (int row = 0; row < 3; row++) R(row, col) = v[3 * col + row];
    return R;
}

// Payload frame fitted to the four measured palm points: the rotation Ro and position po that
// best map the grasp points r_h (payload frame) onto the palms, in the least-squares sense
// (Kabsch: SVD of the cross-covariance; det correction keeps it a rotation).
static void fitPayloadToPalms(const CoopNMPCParams& P, const simWorldIPC& w, Eigen::Vector3d& po, Eigen::Matrix3d& Ro)
{
    Eigen::Vector3d rc = Eigen::Vector3d::Zero(), pc = Eigen::Vector3d::Zero();
    for (int h = 0; h < 4; h++) {
        rc += Eigen::Vector3d(P.r[h][0], P.r[h][1], P.r[h][2]) / 4.0;
        pc += Eigen::Vector3d(w.palm_pos[h][0], w.palm_pos[h][1], w.palm_pos[h][2]) / 4.0;
    }
    Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
    for (int h = 0; h < 4; h++) {
        const Eigen::Vector3d a = Eigen::Vector3d(P.r[h][0], P.r[h][1], P.r[h][2]) - rc;
        const Eigen::Vector3d b = Eigen::Vector3d(w.palm_pos[h][0], w.palm_pos[h][1], w.palm_pos[h][2]) - pc;
        C += b * a.transpose();
    }
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(C, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
    D(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant();
    Ro = svd.matrixU() * D * svd.matrixV().transpose();
    po = pc - Ro * rc;
}

// Step 1 of Sec. 9.1: measured bases (pelvis x, y, yaw) and payload pose, then the hands are put
// on the rigid grasps (projectToGrasp). yawPrev keeps each yaw continuous (no jump at +-pi),
// so the warm start never sees a 2 pi step.
// Payload pose: "box" -> the box's own pose (mocap on the box). "palms" -> fitted to the four
// palms: the robots control the palms and the box only sits on them, so following the box
// would make the hands chase it when it slides (that dropped it in the first test).
static void measuredState(const CoopNMPC& nmpc, const simWorldIPC& w, double yawPrev[2], double x[COOP_NX],
                          const std::string& estimate)
{
    for (int i = 0; i < COOP_NX; i++) x[i] = 0.0;
    for (int r = 0; r < 2; r++) {
        const double yaw = yawPrev[r] + wrapToPi(quatYaw(w.pelvis_quat[r]) - yawPrev[r]);
        yawPrev[r] = yaw;
        x[3 * r + 0] = w.pelvis_pos[r][0];
        x[3 * r + 1] = w.pelvis_pos[r][1];
        x[3 * r + 2] = yaw;
    }
    Eigen::Matrix3d Ro = quatToRot(w.box_quat);
    Eigen::Vector3d po(w.box_pos[0], w.box_pos[1], w.box_pos[2]);
    if (estimate == "palms") {
        fitPayloadToPalms(nmpc.params(), w, po, Ro);
    } else if (estimate == "hybrid") {
        // x, y, yaw of the box; height, roll, pitch of the palm fit (Z-Y-X angles).
        Eigen::Vector3d pf;
        Eigen::Matrix3d Rf;
        fitPayloadToPalms(nmpc.params(), w, pf, Rf);
        const double yawBox = std::atan2(Ro(1, 0), Ro(0, 0));
        const double pitchFit = -std::asin(std::max(-1.0, std::min(1.0, Rf(2, 0))));
        const double rollFit = std::atan2(Rf(2, 1), Rf(2, 2));
        Ro = rotZ(yawBox) * Eigen::AngleAxisd(pitchFit, Eigen::Vector3d::UnitY()).toRotationMatrix()
                          * Eigen::AngleAxisd(rollFit, Eigen::Vector3d::UnitX()).toRotationMatrix();
        po.z() = pf.z();
    }
    for (int i = 0; i < 3; i++) x[54 + i] = po[i];
    for (int col = 0; col < 3; col++)
        for (int row = 0; row < 3; row++) x[57 + 3 * col + row] = Ro(row, col);
    nmpc.projectToGrasp(x);
}

// The policy's palm command for robot r from a state x of the NMPC (Sec. 2.1 / 9.1 step 3):
// the hand pose relative to that state's pelvis, in the heading frame (yaw only),
// with the height measured from the floor (the policy's hand_pose_command frame).
// MATLAB hand h = 2r + side; left = side 0.
// Where each palm should be, in the world, for an NMPC state x.
// - Orientation: the NMPC's hand frame turned about the fingers' axis (x of the hand frame) by the
//   scenario's palm tilt: left palm by -tilt, right by +tilt (up-and-in; 90 = palm up). A fixed
//   rotation in the hand frame, so the NMPC model (palm point positions, rigid grasp) is unchanged.
// - Position: the NMPC's palm point, moved along the palm's normal (the side the palm faces) by
//   `offset[h]`: + into the box (squeeze), - away from it (pre-grasp).
enum PalmMode { PALM_PLAIN, PALM_PREGRASP, PALM_CONTACT };

static Eigen::Matrix3d palmTiltRot(int side, double tilt)
{
    return Eigen::AngleAxisd(side == 0 ? -tilt : tilt, Eigen::Vector3d::UnitX()).toRotationMatrix();
}

// Grasp zeroing: where each palm actually is on the box (set once, when the box is on the palms,
// before the run). Position offset in the payload frame, rotation offset in the hand frame, both
// from the nominal grasp (the NMPC's grasp point and the carry tilt). Every palm target after that
// includes them, so the NMPC carries on from the taped grasp instead of pulling the hands to the
// nominal points through the tape.
struct GraspZero
{
    bool set = false;
    Eigen::Vector3d p[4];
    Eigen::Matrix3d R[4];
};
static GraspZero g_zero;

// grasp_zero: fk. The policy does not put a palm exactly where it is commanded: it settles a little
// off (b), steadily. The NMPC works with where the palms really are (forward kinematics), so every
// hand command takes that error off: command = target - b (position, heading frame) and
// R_command = R_target E^T with E = R_command0^T R_palm0 (both measured at the zeroing). At the
// start this gives back exactly the command already being sent: no jump, and no creep.
struct GraspBias
{
    bool set = false;
    Eigen::Vector3d p[4];       // FK palm - commanded palm, heading frame [m]
    Eigen::Matrix3d E[4];       // commanded -> FK palm rotation, palm frame
};
static GraspBias g_bias;

static void palmTargets(const double x[COOP_NX], const CoopScenario& scen, PalmMode mode,
                        Eigen::Vector3d pos[4], Eigen::Matrix3d rot[4])
{
    for (int h = 0; h < 4; h++) {
        const int o = 6 + 12 * h;
        const int side = h % 2;
        rot[h] = stateRot(x + o + 3) * palmTiltRot(side, scen.palmTilt(h));
        // Palm normal in the untilted hand frame: the left palm faces -y, the right palm +y.
        const Eigen::Vector3d n = rot[h] * Eigen::Vector3d(0.0, side == 0 ? -1.0 : 1.0, 0.0);
        double offset = 0.0;
        if (mode == PALM_PREGRASP) offset = -scen.pregrasp();
        if (mode == PALM_CONTACT) offset = scen.squeeze(h);
        pos[h] = Eigen::Vector3d(x[o], x[o + 1], x[o + 2]) + offset * n;
        if (g_zero.set) {
            pos[h] += stateRot(x + 57) * g_zero.p[h];
            rot[h] = rot[h] * g_zero.R[h];
        }
    }
}

// For the zeroing: the offsets of the palm poses being commanded (hands, each in its robot's
// heading frame, placed with the measured pelvis) from the nominal grasp of the measured payload.
static void graspOffsets(const double x[COOP_NX], const coopCommandIPC hands[2], const CoopScenario& scen,
                         Eigen::Vector3d dp[4], Eigen::Quaterniond dq[4])
{
    Eigen::Vector3d pos[4];
    Eigen::Matrix3d rot[4];
    palmTargets(x, scen, PALM_CONTACT, pos, rot);       // nominal: called before g_zero is set
    const Eigen::Matrix3d Ro = stateRot(x + 57);
    for (int r = 0; r < 2; r++) {
        const Eigen::Matrix3d RB = rotZ(x[3 * r + 2]);
        const Eigen::Vector3d pB(x[3 * r], x[3 * r + 1], 0.0);
        for (int side = 0; side < 2; side++) {
            const int h = 2 * r + side;
            const double* hp = hands[r].hand_pos + 3 * side;
            const double* hq = hands[r].hand_quat + 4 * side;
            const Eigen::Vector3d pc = pB + RB * Eigen::Vector3d(hp[0], hp[1], hp[2]);   // z: height above the floor
            const Eigen::Matrix3d Rc = RB * Eigen::Quaterniond(hq[0], hq[1], hq[2], hq[3]).normalized().toRotationMatrix();
            dp[h] = Ro.transpose() * (pc - pos[h]);
            dq[h] = Eigen::Quaterniond(rot[h].transpose() * Rc);
        }
    }
}

// The policy's palm command for robot r (Sec. 2.1 / 9.1 step 3): the palm target relative to the
// pelvis of state x, in the heading frame (yaw only), height measured from the floor (the
// policy's hand_pose_command frame). MATLAB hand h = 2r + side; left = side 0.
static void handCommand(const double x[COOP_NX], int r, coopCommandIPC& cmd, const CoopScenario& scen, PalmMode mode)
{
    Eigen::Vector3d pos[4];
    Eigen::Matrix3d rot[4];
    palmTargets(x, scen, mode, pos, rot);
    const Eigen::Matrix3d RB = rotZ(x[3 * r + 2]);
    const Eigen::Vector3d pB(x[3 * r], x[3 * r + 1], 0.0);
    for (int side = 0; side < 2; side++) {
        const int h = 2 * r + side;
        Eigen::Vector3d xi = RB.transpose() * (pos[h] - pB);   // z stays the height above the floor
        Eigen::Matrix3d Rc = RB.transpose() * rot[h];
        if (g_bias.set) {                                         // grasp_zero: fk (see GraspBias)
            xi -= g_bias.p[h];
            Rc = Rc * g_bias.E[h].transpose();
        }
        for (int i = 0; i < 3; i++) cmd.hand_pos[3 * side + i] = xi[i];
        const Eigen::Quaterniond q(Rc);
        cmd.hand_quat[4 * side + 0] = q.w();
        cmd.hand_quat[4 * side + 1] = q.x();
        cmd.hand_quat[4 * side + 2] = q.y();
        cmd.hand_quat[4 * side + 3] = q.z();
    }
}

// Largest error of the sim palms to their targets for state x, [m] and [deg].
static void palmError(const double x[COOP_NX], const simWorldIPC& w, const CoopScenario& scen, PalmMode mode,
                      double& posErr, double& rotErrDeg)
{
    Eigen::Vector3d pos[4];
    Eigen::Matrix3d rot[4];
    palmTargets(x, scen, mode, pos, rot);
    posErr = 0.0;
    rotErrDeg = 0.0;
    for (int h = 0; h < 4; h++) {
        posErr = std::max(posErr, (Eigen::Vector3d(w.palm_pos[h][0], w.palm_pos[h][1], w.palm_pos[h][2]) - pos[h]).norm());
        const Eigen::AngleAxisd e(quatToRot(w.palm_quat[h]).transpose() * rot[h]);
        rotErrDeg = std::max(rotErrDeg, std::fabs(e.angle()) * 180.0 / M_PI);
    }
}

// Resting box: has it fallen off? Lost when its frame is far from the payload frame fitted to the
// four palms, or near the floor.
static bool boxDropped(const CoopNMPCParams& P, const simWorldIPC& w, double& dist)
{
    // The box frame sits on the payload frame fitted to the four palms while the box is held.
    Eigen::Vector3d po;
    Eigen::Matrix3d Ro;
    fitPayloadToPalms(P, w, po, Ro);
    dist = (po - Eigen::Vector3d(w.box_pos[0], w.box_pos[1], w.box_pos[2])).norm();
    return dist > 0.15 || w.box_pos[2] < 0.5;
}

// Extra log columns of sim runs (see plot_coop_nmpc_log.m, figure 6).
// Palms measured by each robot's forward kinematics (g1_ctrl status: heading frame, z from the
// floor), turned into the world with that robot's pelvis x, y, yaw (sim ground truth now, mocap on
// hardware): p_world = [x, y, 0] + Rz(yaw) p_heading, R_world = Rz(yaw) R_heading. The exact
// inverse of handCommand(), so a constant pelvis error cancels within each robot's own loop.
// The palm measurement of the coordinator; the log also compares it with the simulator's palms.
struct FkPalms
{
    bool valid[4] = {false, false, false, false};
    Eigen::Vector3d pos[4];
    Eigen::Matrix3d rot[4];
};
static FkPalms g_fk;   // this cycle's FK palms (one coordinator thread; read by simExtras)
// This cycle's obstacle slots as sent to the solver (x, y, z, radius, active per slot), for the log:
// tracked obstacles and bars move, so the _obstacles.csv of the start is not enough.
static std::vector<double> g_obsPar(COOP_NOBS_PAR * COOP_NOBS_SLOTS, 0.0);
static double g_refTime = 0.0;   // the reference clock this cycle (paused reference), for the log

static void fkPalmsToWorld(const coopStatusIPC st[2], const simWorldIPC& w, FkPalms& fk)
{
    for (int r = 0; r < 2; r++) {
        const Eigen::Matrix3d Rz = rotZ(quatYaw(w.pelvis_quat[r]));
        const Eigen::Vector3d pB(w.pelvis_pos[r][0], w.pelvis_pos[r][1], 0.0);
        for (int side = 0; side < 2; side++) {
            const int h = 2 * r + side;
            fk.valid[h] = st[r].palm_valid == 1;
            if (!fk.valid[h]) continue;
            const double* p = st[r].palm_pos + 3 * side;
            const double* q = st[r].palm_quat + 4 * side;
            fk.pos[h] = pB + Rz * Eigen::Vector3d(p[0], p[1], p[2]);   // z: height above the floor
            fk.rot[h] = Rz * Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized().toRotationMatrix();
        }
    }
}

// Mocap health for the log (simExtras): per body (G1_A, G1_B, Payload) the age of the last accepted
// pose [ms] and the number of rejected poses; and whether the measurement was used this cycle.
struct MocapLog
{
    double ageMs[3] = {0, 0, 0};
    int rejected[3] = {0, 0, 0};
    int ok = 0;
};
static MocapLog g_mocapLog;

// Tilt from vertical of a rotation (angle between its z axis and the world z) [deg].
static double tiltDeg(const Eigen::Matrix3d& R)
{
    return std::acos(std::max(-1.0, std::min(1.0, R(2, 2)))) * 180.0 / M_PI;
}

// Plausibility of a mocap measurement (bodies can be swapped or mis-tracked, not only lost).
static bool plausible(const simWorldIPC& w, const MocapConfig& c, std::string& why)
{
    char buf[160];
    for (int r = 0; r < 2; r++) {
        const double z = w.pelvis_pos[r][2];
        const double tilt = tiltDeg(quatToRot(w.pelvis_quat[r]));
        if (z < c.pelvisZ[0] || z > c.pelvisZ[1] || tilt > c.maxTiltDeg) {
            std::snprintf(buf, sizeof(buf), "robot %c pelvis at height %.2f m, tilt %.0f deg: implausible", 'A' + r, z, tilt);
            why = buf;
            return false;
        }
    }
    const double bz = w.box_pos[2];
    const double btilt = tiltDeg(quatToRot(w.box_quat));
    if (bz < c.payloadZ[0] || bz > c.payloadZ[1] || btilt > c.maxTiltDeg) {
        std::snprintf(buf, sizeof(buf), "payload at height %.2f m, tilt %.0f deg: implausible", bz, btilt);
        why = buf;
        return false;
    }
    const double d = std::hypot(w.pelvis_pos[0][0] - w.pelvis_pos[1][0], w.pelvis_pos[0][1] - w.pelvis_pos[1][1]);
    if (d < c.robotDist[0] || d > c.robotDist[1]) {
        std::snprintf(buf, sizeof(buf), "robots %.2f m apart: implausible", d);
        why = buf;
        return false;
    }
    return true;
}


// The pelvis and box poses the NMPC needs, from motion capture, into w (palms: fkPalmsToWorld):
//   pelvis = (mocap torso body * torsoOffset[r]) * (torso_link in the pelvis frame, g1_ctrl's FK)^-1
//   payload frame = mocap payload body * payloadOffset
// False (and why) if a body was never seen or a robot sends no forward kinematics yet.
// A bar from its Motive body (Obstacle_k): the body was made with the cylinder upright, so its z axis is
// the cylinder's axis, pointing to the end the markers are on; the markers' centre (the body's position)
// lies on the axis, obstacle_marker_above_top_m past that end (hardware; the simulator sends the end
// itself). So: axis a = q z, centre c = p - a (length / 2 + marker offset).
static void barFromMocap(const MocapBody& b, const CoopScenario::Bar& bar, double markerOffset,
                         Eigen::Vector3d& c, Eigen::Vector3d& a)
{
    a = (b.q * Eigen::Vector3d::UnitZ()).normalized();
    c = b.p - a * (0.5 * bar.length + markerOffset);
}

// Obstacles from motion capture (scenario obstacles_mocap), at the start of the run, after the scenario is
// placed at the box.
//   Posts (obstacles): each Motive body Obstacle_k must be tracked now and lie within max_offset_m of where
//   the scenario puts obstacle k, with its top within max_height_offset_m of the scenario's (top = marker z -
//   obstacle_marker_above_top_m on hardware; the simulator sends the top). Then its x, y and height replace
//   the scenario's (sphere centre z = top - radius; the radius stays).
//   Bars: the bar's body (mocap: k) must be tracked, its axis pitch within 10 deg of the scenario's and 30 deg of the
//   scenario's direction, its centre within max_offset_m (top view) and its axis height within
//   max_height_offset_m of the scenario's. Then its pose replaces the scenario's (and its spheres follow).
// Prints a line per obstacle and bar. False (no start) if one fails.
static bool latchObstacles(const MocapReceiver& mc, const MocapConfig& cfg, CoopScenario& scen, double now)
{
    bool ok = true;
    std::vector<Eigen::Vector3d> meas(scen.numPosts());   // x, y, top [m]
    for (int k = 0; k < scen.numPosts(); k++) {
        const int id = cfg.obstacleIds[scen.postMocap(k) - 1];
        const MocapBody b = mc.body(id);
        const double ex = scen.obstacles()[k][0], ey = scen.obstacles()[k][1];
        const double etop = scen.obstacles()[k][2] + scen.obstacles()[k][3];   // scenario z = sphere centre: top = z + r
        if (!b.seen || !mc.fresh(id, now)) {
            std::printf("[coop]   Obstacle_%d (mocap body %d): NOT TRACKED (expected at %.3f, %.3f)\n", scen.postMocap(k), id, ex, ey);
            ok = false;
            continue;
        }
        meas[k] = Eigen::Vector3d(b.p.x(), b.p.y(), b.p.z() - cfg.obstacleMarkerAboveTop);
        const double off = std::hypot(meas[k].x() - ex, meas[k].y() - ey);
        const double dtop = meas[k].z() - etop;
        const bool far = off > scen.obstacleMaxOffsetM();
        const bool badTop = std::fabs(dtop) > scen.obstacleMaxHeightOffsetM();
        std::printf("[coop]   Obstacle_%d: measured (%.3f, %.3f) top %.3f, expected (%.3f, %.3f) top %.3f: %.1f cm off, "
                    "top %+.1f cm%s%s\n", scen.postMocap(k), meas[k].x(), meas[k].y(), meas[k].z(), ex, ey, etop, 100 * off,
                    100 * dtop, far ? "  <-- TOO FAR" : "", badTop ? "  <-- HEIGHT" : "");
        if (far || badTop) ok = false;
    }
    std::vector<Eigen::Vector3d> barC(scen.numBars()), barA(scen.numBars());
    for (int i = 0; i < scen.numBars(); i++) {
        const CoopScenario::Bar& bar = scen.bar(i);
        const int id = cfg.obstacleIds[bar.mocap - 1];
        const MocapBody b = mc.body(id);
        const Eigen::Vector3d& ec = scen.barCenterExpected(i);
        const Eigen::Vector3d& ea = scen.barAxisExpected(i);
        if (!b.seen || !mc.fresh(id, now)) {
            std::printf("[coop]   bar %d = Obstacle_%d (mocap body %d): NOT TRACKED (expected centre %.3f, %.3f)\n",
                        i + 1, bar.mocap, id, ec.x(), ec.y());
            ok = false;
            continue;
        }
        barFromMocap(b, bar, cfg.obstacleMarkerAboveTop, barC[i], barA[i]);
        const Eigen::Vector3d& c = barC[i];
        const Eigen::Vector3d& a = barA[i];
        const double tiltDeg = std::asin(std::max(-1.0, std::min(1.0, a.z()))) * 180 / M_PI;   // + = marker end up
        const double tiltExpDeg = std::asin(std::max(-1.0, std::min(1.0, ea.z()))) * 180 / M_PI;
        const double dirDeg = std::acos(std::max(-1.0, std::min(1.0, Eigen::Vector2d(a.x(), a.y()).normalized()
                                                                       .dot(Eigen::Vector2d(ea.x(), ea.y()).normalized())))) * 180 / M_PI;
        const double off = std::hypot(c.x() - ec.x(), c.y() - ec.y());
        const double dz = c.z() - ec.z();
        const bool bad = std::fabs(tiltDeg - tiltExpDeg) > 10.0 || dirDeg > 30.0 || off > scen.obstacleMaxOffsetM() ||
                         std::fabs(dz) > scen.obstacleMaxHeightOffsetM();
        const Eigen::Vector3d e0 = c - 0.5 * bar.length * a, e1 = c + 0.5 * bar.length * a;
        std::printf("[coop]   bar %d (Obstacle_%d): centre (%.3f, %.3f) axis height %.3f (bottom %.3f), ends (%.2f, %.2f) - "
                    "(%.2f, %.2f), axis pitch %+.0f deg (expected %+.0f), %.0f deg from the scenario's direction; expected centre (%.3f, %.3f) "
                    "height %.3f: %.1f cm off, height %+.1f cm%s\n", i + 1, bar.mocap, c.x(), c.y(), c.z(),
                    c.z() - bar.radius, e0.x(), e0.y(), e1.x(), e1.y(), tiltDeg, tiltExpDeg, dirDeg, ec.x(), ec.y(), ec.z(), 100 * off,
                    100 * dz, bad ? "  <-- NOT AS EXPECTED" : "");
        if (bad) ok = false;
    }
    if (!ok) {
        std::printf("[coop] NO START: obstacles from mocap: one is not tracked, more than %.1f cm from where the "
                    "scenario puts it (relative to the box), or its height more than %.1f cm from the scenario's (a bar "
                    "also: axis pitch > 10 deg from the scenario's or > 30 deg from its direction). Check the Motive "
                    "bodies, their placement and obstacle_marker_above_top_m (mocap.yaml).\n",
                    100 * scen.obstacleMaxOffsetM(), 100 * scen.obstacleMaxHeightOffsetM());
        return false;
    }
    for (int k = 0; k < scen.numPosts(); k++)   // sphere centre = measured top - radius
        scen.setObstacleXYZ(k, meas[k].x(), meas[k].y(), meas[k].z() - scen.obstacles()[k][3]);
    for (int i = 0; i < scen.numBars(); i++) scen.setBarPose(i, barC[i], barA[i]);
    std::printf("[coop] obstacles from mocap: %d posts (x, y, height), %d bars (pose)%s\n", scen.numPosts(), scen.numBars(),
                scen.obstaclesTracked() ? ", updated every step while seen" : ", fixed for the run");
    return true;
}

// tracked obstacles: each step, move each post halfway to its fresh mocap position and height, and each bar's
// centre and axis halfway to its fresh mocap pose (a light filter); a hidden or rejected one keeps its last
// pose. Does not stop anything (only the robots and the box do).
static void updateTrackedObstacles(const MocapReceiver& mc, const MocapConfig& cfg, CoopScenario& scen, double now)
{
    for (int k = 0; k < scen.numPosts(); k++) {
        const int id = cfg.obstacleIds[scen.postMocap(k) - 1];
        if (!mc.fresh(id, now)) continue;
        const MocapBody b = mc.body(id);
        const double x = scen.obstacles()[k][0], y = scen.obstacles()[k][1], z = scen.obstacles()[k][2];
        const double zm = b.p.z() - cfg.obstacleMarkerAboveTop - scen.obstacles()[k][3];   // measured sphere centre
        scen.setObstacleXYZ(k, x + 0.5 * (b.p.x() - x), y + 0.5 * (b.p.y() - y), z + 0.5 * (zm - z));
    }
    for (int i = 0; i < scen.numBars(); i++) {
        const int id = cfg.obstacleIds[scen.bar(i).mocap - 1];
        if (!mc.fresh(id, now)) continue;
        Eigen::Vector3d c, a;
        barFromMocap(mc.body(id), scen.bar(i), cfg.obstacleMarkerAboveTop, c, a);
        const Eigen::Vector3d& c0 = scen.barCenter(i);
        const Eigen::Vector3d& a0 = scen.barAxis(i);
        scen.setBarPose(i, c0 + 0.5 * (c - c0), a0 + 0.5 * (a - a0));   // setBarPose normalizes the axis
    }
}

static bool measureFromMocap(const MocapReceiver& mc, const MocapConfig& cfg, const coopStatusIPC st[2],
                             double now, simWorldIPC& w, std::string& why)
{
    const char* names[3] = {"G1_A", "G1_B", "Payload"};
    for (int i = 0; i < 3; i++) {
        if (!mc.body(cfg.id[i]).seen) {
            why = std::string("no mocap pose of ") + names[i] + " yet";
            return false;
        }
        if (!mc.fresh(cfg.id[i], now)) {
            char buf[120];
            std::snprintf(buf, sizeof(buf), "mocap lost %s (last good pose %.0f ms ago)", names[i],
                          1000 * mc.age(cfg.id[i], now));
            why = buf;
            return false;
        }
    }
    for (int r = 0; r < 2; r++) {
        if (st[r].palm_valid != 1) {
            why = std::string("robot ") + (r == 0 ? "A" : "B") + " sends no forward kinematics (not in CoopNMPC)";
            return false;
        }
        Eigen::Isometry3d torsoInPelvis = Eigen::Isometry3d::Identity();
        torsoInPelvis.linear() = Eigen::Quaterniond(st[r].torso_quat[0], st[r].torso_quat[1], st[r].torso_quat[2],
                                                    st[r].torso_quat[3]).normalized().toRotationMatrix();
        torsoInPelvis.translation() = Eigen::Vector3d(st[r].torso_pos[0], st[r].torso_pos[1], st[r].torso_pos[2]);
        const Eigen::Isometry3d pelvis = bodyPose(mc.body(cfg.id[r])) * cfg.torsoOffset[r] * torsoInPelvis.inverse();
        const Eigen::Quaterniond q(pelvis.linear());
        for (int k = 0; k < 3; k++) w.pelvis_pos[r][k] = pelvis.translation()[k];
        w.pelvis_quat[r][0] = q.w(); w.pelvis_quat[r][1] = q.x(); w.pelvis_quat[r][2] = q.y(); w.pelvis_quat[r][3] = q.z();
    }
    const Eigen::Isometry3d payload = bodyPose(mc.body(cfg.id[2])) * cfg.payloadOffset;
    const Eigen::Quaterniond q(payload.linear());
    for (int k = 0; k < 3; k++) w.box_pos[k] = payload.translation()[k];
    w.box_quat[0] = q.w(); w.box_quat[1] = q.x(); w.box_quat[2] = q.y(); w.box_quat[3] = q.z();
    return true;
}

static std::vector<std::string> simExtraNames()
{
    std::vector<std::string> n = {"vmeas_1x", "vmeas_1y", "wmeas_1z", "vmeas_2x", "vmeas_2y", "wmeas_2z"};
    for (const char* h : {"1L", "1R", "2L", "2R"})
        for (const char* a : {"x", "y", "z"}) n.push_back(std::string("palm_") + h + "_" + a);
    n.push_back("box_tilt_deg");
    n.push_back("pelvis_z_1");
    n.push_back("pelvis_z_2");
    // Contact forces on the box per hand (normal, friction), from anything else, and how far the
    // box frame is from the palms' centroid (0 while it rests as placed; it grows when it slides).
    for (const char* h : {"1L", "1R", "2L", "2R"}) n.push_back(std::string("fn_") + h);
    for (const char* h : {"1L", "1R", "2L", "2R"}) n.push_back(std::string("ft_") + h);
    n.push_back("fn_other");
    n.push_back("box_slip");
    for (const char* h : {"1L", "1R", "2L", "2R"}) n.push_back(std::string("tape_f_") + h);
    for (const char* h : {"1L", "1R", "2L", "2R"}) n.push_back(std::string("tape_broken_") + h);
    // Arms: the palm pose commanded to the policy (pelvis heading frame, height above the floor)
    // and the palm pose reached, measured in the same frame.
    for (const char* h : {"1L", "1R", "2L", "2R"}) {
        for (const char* kind : {"cmd", "meas"}) {
            for (const char* a : {"x", "y", "z", "qw", "qx", "qy", "qz"}) {
                n.push_back(std::string(kind) + "_" + h + "_" + a);
            }
        }
    }
    // Forward-kinematics palms (from g1_ctrl) minus the simulator's palms: world x, y, z [m] and
    // the rotation angle between them [deg]. NaN while a robot sends no palms.
    for (const char* h : {"1L", "1R", "2L", "2R"})
        for (const char* a : {"dx", "dy", "dz", "drot"}) n.push_back(std::string("fk_") + h + "_" + a);
    // What the NMPC measured (mocap + forward kinematics + test noise) minus the simulator's truth:
    // each pelvis x, y [m] and yaw [deg]; the payload frame x, y, z [m] and rotation [deg].
    for (const char* r : {"A", "B"})
        for (const char* a : {"dx", "dy", "dyaw"}) n.push_back(std::string("mc_") + r + "_" + a);
    for (const char* a : {"dx", "dy", "dz", "drot"}) n.push_back(std::string("mc_box_") + a);
    for (const char* b : {"G1_A", "G1_B", "Payload"}) {
        n.push_back(std::string("mc_age_ms_") + b);
        n.push_back(std::string("mc_rejected_") + b);
    }
    n.push_back("mc_ok");
    // The solver's obstacle slots this cycle (posts and bar spheres): centre, radius, active (1 = on).
    for (int l = 0; l < COOP_NOBS_SLOTS; l++)
        for (const char* a : {"x", "y", "z", "r", "on"}) n.push_back("obs" + std::to_string(l) + "_" + a);
    n.push_back("ref_time");   // the reference clock (= t unless scenario reference_pause)
    return n;
}

static std::vector<double> simExtras(const simWorldIPC& w, const double x[COOP_NX], const coopCommandIPC hands[2],
                                     const CoopNMPCParams& P)
{
    std::vector<double> e;
    for (int r = 0; r < 2; r++) {
        const Eigen::Matrix3d RB = rotZ(x[3 * r + 2]);
        const Eigen::Vector3d v = RB.transpose() * Eigen::Vector3d(w.pelvis_linvel[r][0], w.pelvis_linvel[r][1], 0.0);
        e.push_back(v.x());
        e.push_back(v.y());
        e.push_back(w.pelvis_angvel[r][2]);
    }
    for (int h = 0; h < 4; h++)
        for (int i = 0; i < 3; i++) e.push_back(w.palm_pos[h][i]);
    const Eigen::Vector3d zBox = quatToRot(w.box_quat).col(2);
    e.push_back(std::acos(std::min(1.0, std::max(-1.0, zBox.z()))) * 180.0 / M_PI);
    e.push_back(w.pelvis_pos[0][2]);
    e.push_back(w.pelvis_pos[1][2]);
    for (int h = 0; h < 4; h++) e.push_back(w.hand_fn[h]);
    for (int h = 0; h < 4; h++) e.push_back(w.hand_ft[h]);
    e.push_back(w.other_fn);
    double slip;
    boxDropped(P, w, slip);
    e.push_back(slip);
    for (int h = 0; h < 4; h++) e.push_back(w.tape_force[h]);
    for (int h = 0; h < 4; h++) e.push_back(w.tape_broken[h]);
    for (int r = 0; r < 2; r++) {
        // Measured pelvis frame: yaw only, origin at the pelvis, height above the floor.
        const Eigen::Matrix3d RB = rotZ(quatYaw(w.pelvis_quat[r]));
        for (int side = 0; side < 2; side++) {
            const int h = 2 * r + side;
            for (int i = 0; i < 3; i++) e.push_back(hands[r].hand_pos[3 * side + i]);
            for (int i = 0; i < 4; i++) e.push_back(hands[r].hand_quat[4 * side + i]);
            Eigen::Vector3d rel = RB.transpose() * Eigen::Vector3d(w.palm_pos[h][0] - w.pelvis_pos[r][0],
                                                                   w.palm_pos[h][1] - w.pelvis_pos[r][1], 0.0);
            rel.z() = w.palm_pos[h][2];
            const Eigen::Quaterniond q(RB.transpose() * quatToRot(w.palm_quat[h]));
            for (int i = 0; i < 3; i++) e.push_back(rel[i]);
            e.push_back(q.w()); e.push_back(q.x()); e.push_back(q.y()); e.push_back(q.z());
        }
    }
    for (int h = 0; h < 4; h++) {
        if (!g_fk.valid[h]) {
            for (int i = 0; i < 4; i++) e.push_back(std::nan(""));
            continue;
        }
        for (int i = 0; i < 3; i++) e.push_back(g_fk.pos[h][i] - w.palm_pos[h][i]);
        const Eigen::AngleAxisd d(quatToRot(w.palm_quat[h]).transpose() * g_fk.rot[h]);
        e.push_back(std::fabs(d.angle()) * 180.0 / M_PI);
    }
    for (int r = 0; r < 2; r++) {
        e.push_back(x[3 * r] - w.pelvis_pos[r][0]);
        e.push_back(x[3 * r + 1] - w.pelvis_pos[r][1]);
        e.push_back(wrapToPi(x[3 * r + 2] - quatYaw(w.pelvis_quat[r])) * 180.0 / M_PI);
    }
    for (int i = 0; i < 3; i++) e.push_back(x[54 + i] - w.box_pos[i]);
    const Eigen::AngleAxisd db(quatToRot(w.box_quat).transpose() * stateRot(x + 57));
    e.push_back(std::fabs(db.angle()) * 180.0 / M_PI);
    for (int i = 0; i < 3; i++) {
        e.push_back(g_mocapLog.ageMs[i]);
        e.push_back(g_mocapLog.rejected[i]);
    }
    e.push_back(g_mocapLog.ok);
    // the log has COOP_NOBS_SLOTS slot columns: an ablation solver with other slot counts logs its first ones,
    // padded with zeros (off)
    for (int i = 0; i < COOP_NOBS_PAR * COOP_NOBS_SLOTS; i++)
        e.push_back(i < static_cast<int>(g_obsPar.size()) ? g_obsPar[i] : 0.0);
    e.push_back(g_refTime);
    return e;
}

// Shadow mode (--shadow): from RUN on, every robot gets "hold" (no walking, hands at the pose of the
// zeroed grasp) whatever the coordinator computes; the computed commands only go to the log.
// The hold pose is taken at the start (RB + A) from the hands then commanded, so it is never empty,
// whatever happens after (2026-12-11: a refused start sent an all-zero pose and snapped a wrist).
static bool g_shadow = false;
static coopCommandIPC g_shadowHands[2];
static bool g_shadowHandsSet = false;

// Every command, whatever its source, is checked here before it goes to a robot: all numbers finite,
// hand rotations unit quaternions, positions within 1 m. A bad one is NOT sent (g1_ctrl then stands
// still and holds the hands after its command timeout) and stops the coordinator's run; g1_ctrl
// checks the same again on its side.
static bool g_badCommand = false;

static const char* commandProblemBasic(const coopCommandIPC& c)
{
    for (int i = 0; i < 3; i++)
        if (!std::isfinite(c.vel[i])) return "walking command not finite";
    for (int i = 0; i < 6; i++)
        // 1.2 m (was 1.0): a garbage check only; the command monitor's palm box (z up to 1.10 m) is the real limit, and
        // 1.0 rejected legitimate palm targets between 1.0 and 1.1 m (box lifted over an obstacle). ablations_ral 2026-12-22
        if (!std::isfinite(c.hand_pos[i]) || std::fabs(c.hand_pos[i]) > 1.2) return "hand position not finite or > 1.2 m";
    for (int h = 0; h < 2; h++) {
        double n2 = 0.0;
        for (int i = 0; i < 4; i++) n2 += c.hand_quat[4 * h + i] * c.hand_quat[4 * h + i];
        if (!std::isfinite(n2) || std::fabs(std::sqrt(n2) - 1.0) > 0.01) return "hand rotation not a unit quaternion";
    }
    return nullptr;
}

// ---------------------------------------------------------------- ablations (branch ablations_ral, SIM ONLY)
// --solver NAME: another solver variant (NAME_nlp.so / NAME_funcs.so, built by g1_coop_nmpc_formulation --name).
// --qp NAME_qp [--qp-iters n]: baseline, the NMPC's first input filtered by a one-step CBF-QP (see
//     nmpc/ablation/coop_ablation.cpp); the hand targets then come from the model with the FILTERED input.
// --cmd-delay d: each robot receives its NMPC commands d steps (d x 100 ms) late (hold the last one meanwhile).
// Refused with --hardware.
struct AblationSim
{
    std::string qpName;
    int qpIters = 1;
    int cmdDelay = 0;
    casadi::Function qpData, qpSolver;
    std::vector<double> qlb, qub;
    int nq = 0;
    int qpFails = 0;
    double dwzMax = 0.0;        // --dwz-max: the QP also keeps each robot's turn rate within this of the last one sent
    double wzPrev[2] = {0.0, 0.0};
};
static AblationSim g_abl;

static void ablationLoadQp()
{
    if (g_abl.qpName.empty()) return;
    g_abl.qpData = casadi::external("qp_data", g_abl.qpName + ".so");
    casadi::Function qb = casadi::external("qp_bounds", g_abl.qpName + ".so");
    std::vector<casadi::DM> b = qb(std::vector<casadi::DM>{});
    g_abl.qlb = b[0].nonzeros();
    g_abl.qub = b[1].nonzeros();
    g_abl.nq = static_cast<int>(g_abl.qlb.size());
    casadi::SpDict qp = {{"h", casadi::Sparsity::dense(COOP_NU, COOP_NU)}, {"a", casadi::Sparsity::dense(g_abl.nq, COOP_NU)}};
    casadi::Dict o;
    o["printLevel"] = "none";
    o["error_on_fail"] = false;
    g_abl.qpSolver = casadi::conic("cbfqp", "qpoases", qp, o);
    std::printf("[ablation] CBF-QP filter %s: %d constraints, up to %d linearizations\n", g_abl.qpName.c_str(), g_abl.nq,
                g_abl.qpIters);
}

// Filter u (in place) through the one-step CBF-QP. Returns false if a QP failed (u = 0: stop).
static bool ablationFilter(const double x[COOP_NX], double u[COOP_NU], const std::vector<double>& obs)
{
    const std::vector<double> un(u, u + COOP_NU);
    std::vector<double> ui = un;
    for (int it = 0; it < g_abl.qpIters; it++) {
        std::vector<casadi::DM> d = g_abl.qpData(std::vector<casadi::DM>{
            casadi::DM(std::vector<double>(x, x + COOP_NX)), casadi::DM(ui), casadi::DM(obs)});
        const std::vector<double> g = d[1].nonzeros();
        double worst = 0.0;
        std::vector<double> lba(g_abl.nq), uba(g_abl.nq);
        for (int j = 0; j < g_abl.nq; j++) {
            worst = std::max(worst, std::max(g_abl.qlb[j] - g[j], g[j] - g_abl.qub[j]));
            lba[j] = std::isinf(g_abl.qlb[j]) ? g_abl.qlb[j] : g_abl.qlb[j] - g[j];
            uba[j] = std::isinf(g_abl.qub[j]) ? g_abl.qub[j] : g_abl.qub[j] - g[j];
        }
        if (g_abl.dwzMax > 0.0) {
            // turn-rate change limit, the same as the NMPC's --dwz-max: rows 24 + 2 / 24 + 5 of the QP are the
            // input bounds of wz (robot 1 / 2), identity rows: g = ui[wz], so the bounds on du shift by -g
            for (int r = 0; r < 2; r++) {
                const int row = 24 + 3 * r + 2;
                const double lo = g_abl.wzPrev[r] - g_abl.dwzMax, hi = g_abl.wzPrev[r] + g_abl.dwzMax;
                lba[row] = std::max(lba[row], lo - g[row]);
                uba[row] = std::min(uba[row], hi - g[row]);
                worst = std::max(worst, std::max(lo - g[row], g[row] - hi));
            }
        }
        if (it > 0 && worst < 1e-6) break;
        std::vector<double> lin(COOP_NU);
        for (int j = 0; j < COOP_NU; j++) lin[j] = ui[j] - un[j];
        casadi::DMDict arg;
        arg["h"] = casadi::DM::eye(COOP_NU);
        arg["g"] = lin;
        arg["a"] = d[0];
        arg["lba"] = lba;
        arg["uba"] = uba;
        casadi::DMDict res = g_abl.qpSolver(arg);
        if (!g_abl.qpSolver.stats().at("success").as_bool()) {
            for (int j = 0; j < COOP_NU; j++) u[j] = 0.0;
            g_abl.qpFails++;
            return false;
        }
        const std::vector<double> dd = res.at("x").nonzeros();
        for (int j = 0; j < COOP_NU; j++) ui[j] += dd[j];
    }
    for (int j = 0; j < COOP_NU; j++) u[j] = ui[j];
    return true;
}

// --cbfqp-only (with --qp): the pure reactive baseline, NO NMPC. A nominal tracking controller (below) gives u,
// the one-step CBF-QP makes it safe. Gains [1/s]: box position / orientation, pelvis position / heading.
static bool g_cbfqpOnly = false;
static void nominalInput(const double x[COOP_NX], const double ref[COOP_NREF], const CoopNMPCParams& P, double u[COOP_NU])
{
    const double Kp = 1.0, Kr = 1.0, Kb = 1.0, Kpsi = 1.0;
    for (int j = 0; j < COOP_NU; j++) u[j] = 0.0;
    const Eigen::Vector3d po(x[54], x[55], x[56]);
    const Eigen::Matrix3d Ro = stateRot(x + 57);
    const Eigen::Vector3d pd(ref[0], ref[1], ref[2]);
    const Eigen::Matrix3d Rd = stateRot(ref + 3);
    const Eigen::Matrix3d E = Rd * Ro.transpose();           // rotation still to go (world frame)
    const Eigen::Vector3d eR = 0.5 * Eigen::Vector3d(E(2, 1) - E(1, 2), E(0, 2) - E(2, 0), E(1, 0) - E(0, 1));
    Eigen::Vector3d vo = Eigen::Vector3d(ref[12], ref[13], ref[14]) + Kp * (pd - po);
    Eigen::Vector3d wo = Eigen::Vector3d(ref[15], ref[16], ref[17]) + Kr * eR;
    for (int k = 0; k < 3; k++) {
        vo[k] = std::max(-P.uo_max[k], std::min(P.uo_max[k], vo[k]));
        wo[k] = std::max(-P.uo_max[3 + k], std::min(P.uo_max[3 + k], wo[k]));
    }
    for (int k = 0; k < 3; k++) { u[30 + k] = vo[k]; u[33 + k] = wo[k]; }
    // hands: rigidly with the box (the grasp equalities S u_i = A_i u_o)
    for (int h = 0; h < 4; h++) {
        const Eigen::Vector3d ph(x[6 + 12 * h], x[7 + 12 * h], x[8 + 12 * h]);
        const Eigen::Vector3d vh = vo + wo.cross(ph - po);
        const int o = P.rob[h] * 15 + 3 + 6 * P.side[h];
        for (int k = 0; k < 3; k++) { u[o + k] = vh[k]; u[o + 3 + k] = wo[k]; }
    }
    // bases: each pelvis where the carry pose puts it behind its two hands, facing the box
    const double boxYaw = std::atan2(Ro(1, 0), Ro(0, 0));
    for (int i = 0; i < 2; i++) {
        const int hL = 2 * i, hR = 2 * i + 1;
        const Eigen::Vector3d m = 0.5 * (Eigen::Vector3d(x[6 + 12 * hL], x[7 + 12 * hL], x[8 + 12 * hL]) +
                                         Eigen::Vector3d(x[6 + 12 * hR], x[7 + 12 * hR], x[8 + 12 * hR]));
        const double psiD = wrapToPi(boxYaw + P.Qyaw[hL]);
        const double fwd = 0.5 * (P.xibar[hL][0] + P.xibar[hR][0]);   // hands' midpoint ahead of the pelvis
        const Eigen::Vector2d pdes(m[0] - fwd * std::cos(psiD), m[1] - fwd * std::sin(psiD));
        const Eigen::Vector2d pB(x[3 * i], x[3 * i + 1]);
        const Eigen::Vector3d vm = vo + wo.cross(m - po);              // the hands' midpoint moves with the box
        const Eigen::Vector2d vW = Eigen::Vector2d(vm[0], vm[1]) + Kb * (pdes - pB);
        const double psi = x[3 * i + 2];
        const double c = std::cos(psi), s = std::sin(psi);
        double vb[3] = {c * vW[0] + s * vW[1], -s * vW[0] + c * vW[1], wo[2] + Kpsi * wrapToPi(psiD - psi)};
        for (int k = 0; k < 3; k++) vb[k] = std::max(P.uB_lb[k], std::min(P.uB_ub[k], vb[k]));
        for (int k = 0; k < 3; k++) u[15 * i + k] = vb[k];
    }
}

// --kim-layered (with --qp and a no-CBF solver, e.g. --solver abl/abl_dall): the layered baseline of Kim et al.
// High level: the zero-horizon CBF-QP filters the nominal tracking input (nominalInput) from the measured state.
// Its safe payload twist becomes the reference of the mid level: the NMPC WITHOUT barriers tracks it.
// The reference over the horizon: from the measured box pose at that constant safe twist (the QP has no horizon).
static bool g_kimLayered = false;
static void safeReferenceHorizon(const double x[COOP_NX], const double u[COOP_NU], double Ts, int N, std::vector<double>& ref)
{
    ref.assign(COOP_NREF * (N + 1), 0.0);
    const Eigen::Vector3d po(x[54], x[55], x[56]), vo(u[30], u[31], u[32]), wo(u[33], u[34], u[35]);
    const Eigen::Matrix3d Ro = stateRot(x + 57);
    for (int k = 0; k <= N; k++) {
        double* r = ref.data() + COOP_NREF * k;
        const Eigen::Vector3d pk = po + k * Ts * vo;
        const double th = (k * Ts * wo).norm();
        const Eigen::Matrix3d Rk = (th < 1e-12 ? Eigen::Matrix3d::Identity()
                                                : Eigen::AngleAxisd(th, (k * Ts * wo) / th).toRotationMatrix()) * Ro;
        for (int i = 0; i < 3; i++) r[i] = pk[i];
        for (int c = 0; c < 3; c++)
            for (int rr = 0; rr < 3; rr++) r[3 + 3 * c + rr] = Rk(rr, c);
        for (int i = 0; i < 3; i++) { r[12 + i] = vo[i]; r[15 + i] = wo[i]; }
    }
}

static void publish(int r, int phase, const double vel[3], const coopCommandIPC& hands)
{
    coopCommandIPC cmd = hands;
    for (int i = 0; i < 3; i++) cmd.vel[i] = vel[i];
    if (g_shadow && (phase == COOP_PHASE_RUN || phase == COOP_PHASE_DONE)) {
        if (g_shadowHandsSet) cmd = g_shadowHands[r];   // else: the hands given (the approach command)
        for (int i = 0; i < 3; i++) cmd.vel[i] = 0.0;
    }
    if (phase != COOP_PHASE_WAIT) {                       // WAIT: g1_ctrl ignores the hands
        if (const char* bad = commandProblemBasic(cmd)) {
            if (!g_badCommand)
                std::printf("[coop] BUG: invalid command for robot %c (%s): NOT sent; stopping (the robot stands "
                            "still and holds its hands)\n", 'A' + r, bad);
            g_badCommand = true;
            return;
        }
    }
    cmd.phase = phase;
    cmd.stamp = ipc_coop_nmpc::coopNow();
    ipc_coop_nmpc::writeCommand(r, cmd);
}

// Command monitor (safety layer after the NMPC): is this command safe to send? Checks what the
// robots would receive: finite numbers, walking command inside the NMPC's own bounds and not
// jumping from the last one sent (0.5 m/s, 0.6 rad/s per step), and each palm
// target (heading frame) not jumping from the last command sent, inside a workspace box around the
// carry pose, and not turned far from the nominal carry orientation. Returns "" if safe, else why.
// fatal = a NaN/Inf (stop at once).
static std::string commandProblem(const double u0[COOP_NU], const coopCommandIPC cand[2], const double uLast[2][3],
                                  const coopCommandIPC last[2], const CoopScenario& scen, const CoopNMPCParams& P,
                                  bool& fatal)
{
    char why[200];
    fatal = false;
    const char* uName[3] = {"vx", "vy", "wz"};
    const double* uStepMax = scen.commandVelStep();   // per NMPC step (default 0.5, 0.5, 0.6; normal runs <= 0.38, 0.27, 0.36)
    for (int r = 0; r < 2; r++) {
        for (int i = 0; i < 3; i++) {
            const double u = u0[15 * r + i];
            if (!std::isfinite(u)) { fatal = true; return "walking command is not a number"; }
            if (u < P.uB_lb[i] - 0.05 || u > P.uB_ub[i] + 0.05) {
                std::snprintf(why, sizeof(why), "robot %c %s = %.2f outside [%.2f, %.2f]",
                              'A' + r, uName[i], u, P.uB_lb[i], P.uB_ub[i]);
                return why;
            }
            if (std::fabs(u - uLast[r][i]) > uStepMax[i]) {
                std::snprintf(why, sizeof(why), "robot %c %s jumps %.2f -> %.2f in one step",
                              'A' + r, uName[i], uLast[r][i], u);
                return why;
            }
        }
        for (int side = 0; side < 2; side++) {
            const char* name = side == 0 ? "left" : "right";
            const double* p = cand[r].hand_pos + 3 * side;
            const double* q = cand[r].hand_quat + 4 * side;
            for (int i = 0; i < 3; i++) if (!std::isfinite(p[i])) { fatal = true; return "palm target is not a number"; }
            for (int i = 0; i < 4; i++) if (!std::isfinite(q[i])) { fatal = true; return "palm target is not a number"; }
            const Eigen::Vector3d pos(p[0], p[1], p[2]);
            const Eigen::Quaterniond rot = Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized();
            // a. jump from the last command sent
            const double* lp = last[r].hand_pos + 3 * side;
            const double* lq = last[r].hand_quat + 4 * side;
            const double step = (pos - Eigen::Vector3d(lp[0], lp[1], lp[2])).norm();
            const double stepDeg = rot.angularDistance(Eigen::Quaterniond(lq[0], lq[1], lq[2], lq[3]).normalized()) * 180 / M_PI;
            if (step > scen.commandStepM() || stepDeg > scen.commandStepDeg()) {
                std::snprintf(why, sizeof(why), "robot %c %s palm target jumps %.1f cm / %.0f deg in one step",
                              'A' + r, name, 100 * step, stepDeg);
                return why;
            }
            // b. workspace box (left palm; the right palm's y mirrored)
            const double y = side == 0 ? pos.y() : -pos.y();
            const double* lo = scen.commandBoxMin();
            const double* hi = scen.commandBoxMax();
            if (pos.x() < lo[0] || pos.x() > hi[0] || y < lo[1] || y > hi[1] || pos.z() < lo[2] || pos.z() > hi[2]) {
                std::snprintf(why, sizeof(why), "robot %c %s palm target (%.2f, %.2f, %.2f) outside the workspace box",
                              'A' + r, name, pos.x(), pos.y(), pos.z());
                return why;
            }
            // c. orientation near the carry pose: the scenario's palm tilt, heading frame
            const Eigen::Quaterniond nominal(palmTiltRot(side, scen.palmTilt(2 * r + side)));
            const double offDeg = rot.angularDistance(nominal) * 180 / M_PI;
            if (offDeg > scen.commandRotDeg()) {
                std::snprintf(why, sizeof(why), "robot %c %s palm target turned %.0f deg from the carry pose",
                              'A' + r, name, offDeg);
                return why;
            }
        }
    }
    return "";
}

// Sim test faults (scenario test_faults): corrupt the NMPC's command before the command monitor.
static void applyTestFaults(const CoopScenario& scen, double t, double Ts, double u0[COOP_NU], coopCommandIPC cand[2])
{
    for (const CoopScenario::Fault& f : scen.faults()) {
        const int r = f.hand / 2, side = f.hand % 2;
        double* pz = &cand[r].hand_pos[3 * side + 2];
        if (f.kind == "jump" && t >= f.t && t < f.t + f.duration) *pz -= f.size;
        if (f.kind == "drift" && t >= f.t) *pz -= f.size * (t - f.t);
        if (f.kind == "velocity" && t >= f.t && t < f.t + f.duration) u0[15 * r] += f.size;
        if (f.kind == "nan" && t >= f.t && t < f.t + Ts) cand[r].hand_pos[3 * side] = std::nan("");
    }
}

// Measurement noise for sim tests (--noise-*): what the NMPC sees is the simulator's ground truth
// plus noise, as on hardware (trackers, forward kinematics, a taped hand not where it should be).
// The log's x columns are the noisy state the NMPC saw; the extras (palm_*, meas_*, box_*) stay
// ground truth. Palm rotations are not used by the estimator (the payload fit uses palm
// positions only), so there is no palm rotation noise. Pelvis noise also moves that robot's
// palms (hardware: palm = pelvis tracker + forward kinematics); palm noise is on top of it.
struct MeasNoise
{
    double palmM = 0.0;       // white noise on each palm position, each axis, every step [m]
    double palmBiasM = 0.0;   // constant offset per palm and axis, drawn once (taping) [m]
    double baseM = 0.0;       // white noise on each pelvis x, y [m]
    double baseYawRad = 0.0;  // ... and yaw [rad]
    double boxM = 0.0;        // white noise on the box position [m]
    double boxRotRad = 0.0;   // ... and orientation (random small rotation) [rad]
    unsigned seed = 1;
    std::mt19937 rng;
    double bias[4][3] = {};

    bool on() const { return palmM > 0 || palmBiasM > 0 || baseM > 0 || baseYawRad > 0 || boxM > 0 || boxRotRad > 0; }
    double gauss(double sigma)
    {
        if (sigma <= 0.0) return 0.0;
        std::normal_distribution<double> d(0.0, sigma);   // a new distribution object is cheap
        return d(rng);
    }
    void init()
    {
        rng.seed(seed);
        for (int h = 0; h < 4; h++)
            for (int i = 0; i < 3; i++) bias[h][i] = gauss(palmBiasM);
    }
    void apply(simWorldIPC& w)
    {
        for (int h = 0; h < 4; h++)
            for (int i = 0; i < 3; i++) w.palm_pos[h][i] += bias[h][i] + gauss(palmM);
        // Pelvis tracker error: a small planar shift + yaw of robot r. On hardware the palms are
        // that tracker pose + arm forward kinematics, so the same error moves its two palms too.
        for (int r = 0; r < 2; r++) {
            const Eigen::Vector3d d(gauss(baseM), gauss(baseM), 0.0);
            const Eigen::Matrix3d Rz = Eigen::AngleAxisd(gauss(baseYawRad), Eigen::Vector3d::UnitZ()).toRotationMatrix();
            const Eigen::Vector3d pb(w.pelvis_pos[r][0], w.pelvis_pos[r][1], w.pelvis_pos[r][2]);
            for (int side = 0; side < 2; side++) {
                double* pp = w.palm_pos[2 * r + side];
                const Eigen::Vector3d p = pb + d + Rz * (Eigen::Vector3d(pp[0], pp[1], pp[2]) - pb);
                for (int i = 0; i < 3; i++) pp[i] = p[i];
            }
            w.pelvis_pos[r][0] += d.x();
            w.pelvis_pos[r][1] += d.y();
            const Eigen::Quaterniond q = Eigen::Quaterniond(Rz) *
                Eigen::Quaterniond(w.pelvis_quat[r][0], w.pelvis_quat[r][1], w.pelvis_quat[r][2], w.pelvis_quat[r][3]);
            w.pelvis_quat[r][0] = q.w(); w.pelvis_quat[r][1] = q.x();
            w.pelvis_quat[r][2] = q.y(); w.pelvis_quat[r][3] = q.z();
        }
        for (int i = 0; i < 3; i++) w.box_pos[i] += gauss(boxM);
        if (boxRotRad > 0.0) {
            const Eigen::Vector3d rv(gauss(boxRotRad), gauss(boxRotRad), gauss(boxRotRad));
            Eigen::Quaterniond q(w.box_quat[0], w.box_quat[1], w.box_quat[2], w.box_quat[3]);
            q = Eigen::AngleAxisd(rv.norm(), rv.norm() > 0 ? rv.normalized() : Eigen::Vector3d::UnitZ()) * q;
            w.box_quat[0] = q.w(); w.box_quat[1] = q.x(); w.box_quat[2] = q.y(); w.box_quat[3] = q.z();
        }
    }
};

// The hardware carry pose for robot r, relative to its pelvis (heading frame, height above the
// floor): the NMPC's preferred hand poses (xibar, the policy's "up" preset) with the carry tilt.
// Needs no box: the hands go there, then the box is placed and taped on.
static void carryPoseCommand(const CoopNMPCParams& P, const CoopScenario& scen, int r, coopCommandIPC& cmd)
{
    for (int side = 0; side < 2; side++) {
        const int h = 2 * r + side;
        cmd.hand_pos[3 * side + 0] = P.xibar[h][0];
        cmd.hand_pos[3 * side + 1] = P.xibar[h][1];
        cmd.hand_pos[3 * side + 2] = P.zbar[r] + P.xibar[h][2];
        const Eigen::Quaterniond q(palmTiltRot(side, scen.palmTilt(h)));
        cmd.hand_quat[4 * side + 0] = q.w();
        cmd.hand_quat[4 * side + 1] = q.x();
        cmd.hand_quat[4 * side + 2] = q.y();
        cmd.hand_quat[4 * side + 3] = q.z();
    }
}

// hardware: no simulator (motion capture and the robots only); shadow: compute and log, send hold.
static int runSim(CoopNMPC& nmpc, CoopScenario& scen, MeasNoise& noise, const std::string& tag, bool hardware,
                  bool shadow, bool realMocap)
{
    const CoopNMPCParams& P = nmpc.params();
    const int nh = nmpc.numBarriers();
    const double approachMinS = 3.0;      // after RB + X: let the hands settle at the carry pose
    const double settleS = 1.0;           // after start: hold, average the grasp offsets (zeroing)
    const double statusTimeoutS = 0.5;    // a g1_ctrl that stops reporting has left

    simWorldIPC world{};                   // the simulator's truth (sim only; zeros on hardware)
    if (!hardware) {
        if (!ipc_sim_multi_g1::initSimDataIPC(false)) {
            std::cerr << "Start the simulator first (unitree_mujoco_multi -s .../scene_two_g1_coop_<scenario>.xml), "
                         "or run with --hardware" << std::endl;
            return 1;
        }
        ipc_sim_multi_g1::readWorld(world);
        if (!world.has_box) {
            std::cerr << "The simulator scene has no payload box: use scene_two_g1_coop_<scenario>.xml" << std::endl;
            return 1;
        }
    }
    g_shadow = shadow;
    std::printf("Mode: %s%s%s\n", hardware ? "HARDWARE (no simulator)" : "simulation",
                realMocap && !hardware ? " with REAL OptiTrack (sim robots, real torsos and box)" : "",
                shadow ? ", SHADOW: the robots only hold; NMPC commands are computed and logged, not sent" : "");
    if (!ipc_coop_nmpc::initCoopIPC(true)) {
        return 1;
    }
    // Motion capture: pelvis (via the torso) and payload poses, as on hardware (sim: sim_mocap).
    // Real OptiTrack (hardware, or the sim rehearsal with real mocap): the calibrated offsets.
    const MocapConfig mcfg = loadMocapConfig(MOCAP_CONFIG, hardware || realMocap);
    MocapReceiver mocap;
    if (!mocap.open(mcfg.port, mcfg.limits)) return 1;
    std::printf("Mocap: UDP port %d, bodies G1_A = %d, G1_B = %d, Payload = %d (%s)\n", mcfg.port, mcfg.id[0],
                mcfg.id[1], mcfg.id[2], MOCAP_CONFIG);
    if (scen.obstaclesFromMocap()) {
        // Each post and each bar names its Obstacle_k (posts default to Obstacle_1..numPosts in scenario order).
        int needed = 0;
        for (int k = 0; k < scen.numPosts(); k++) needed = std::max(needed, scen.postMocap(k));
        for (int i = 0; i < scen.numBars(); i++) needed = std::max(needed, scen.bar(i).mocap);
        if (static_cast<int>(mcfg.obstacleIds.size()) < needed) {
            std::cerr << "The scenario takes Obstacle_1.." << needed << " from mocap but " << MOCAP_CONFIG
                      << " lists " << mcfg.obstacleIds.size() << " (bodies: obstacles: [...])" << std::endl;
            return 1;
        }
        for (int i = 0; i < scen.numBars(); i++) {
            for (int k = 0; k < scen.numPosts(); k++) {
                if (scen.bar(i).mocap == scen.postMocap(k)) {
                    std::cerr << "Bar " << i + 1 << " uses Obstacle_" << scen.bar(i).mocap << ", which is also post "
                              << k + 1 << " of the scenario" << std::endl;
                    return 1;
                }
            }
        }
        std::printf("Mocap obstacles:");
        for (int k = 0; k < scen.numPosts(); k++)
            std::printf(" post %d = Obstacle_%d = body %d;", k + 1, scen.postMocap(k), mcfg.obstacleIds[scen.postMocap(k) - 1]);
        for (int i = 0; i < scen.numBars(); i++)
            std::printf(" bar %d = Obstacle_%d = body %d;", i + 1, scen.bar(i).mocap, mcfg.obstacleIds[scen.bar(i).mocap - 1]);
        std::printf("\n");
    }
    std::signal(SIGINT, onSigint);
    if (hardware)
        std::cout << "Coordinator ready. In both g1_ctrl: Velocity, then RB + X (CoopNMPC): the hands go to the "
                     "carry pose. Place and tape the box, then RB + A: zeroing (1 s), then the run." << std::endl;
    else
        std::cout << "Coordinator ready. In both g1_ctrl: Velocity, then RB + X (CoopNMPC). "
                  << "Then RB + A to grasp the box and start." << std::endl;

    enum Stage { WAIT, APPROACH, GRASP, RUN, DONE };
    const char* stageNames[] = {"WAIT", "APPROACH (hands at the carry pose; RB + A to start)", "GRASP (zeroing)", "RUN", "DONE"};
    Stage stage = WAIT;
    double stageStart = ipc_coop_nmpc::coopNow();
    double yawPrev[2] = {P.b1_0[2], P.b2_0[2]};
    double x[COOP_NX];
    double u0[COOP_NU];
    const double zero[3] = {0.0, 0.0, 0.0};
    coopCommandIPC hands[2] = {};

    CoopLog log;
    std::string logFile;
    std::vector<double> ref;
    std::vector<double> obs(COOP_NOBS_PAR * COOP_NOBS_SLOTS, 0.0);
    double ref0[COOP_NREF];
    std::vector<double> h(nh);
    int steps = 0, solved = 0;
    std::vector<double> times;
    double tRun0 = 0.0;
    double tRef = 0.0, tLast = 0.0;   // reference clock (paused reference) and the last cycle's t
    double nextPrint = 0.0;
    // Grasp monitor: the last palm commands sent while the grasp constraints held, and how many
    // NMPC cycles in a row they have been violated.
    coopCommandIPC handsOk[2] = {};
    bool handsOkSet = false;
    int graspViolations = 0;
    int cmdViolations = 0;                 // command monitor: bad NMPC commands in a row
    int measViolations = 0;                // mocap: cycles in a row without a good measurement
    int zeroN = 0;                         // grasp zeroing: samples averaged while the box settles
    Eigen::Vector3d zeroP[4];
    Eigen::Vector4d zeroQ[4];              // quaternion sums (w x y z), same hemisphere
    // grasp_zero: fk: each palm on the box (FK + mocap), and the policy's tracking error
    int fkN = 0;
    Eigen::Vector3d fkD[4], fkB[4];        // sums: palm in the payload frame; FK - commanded palm (heading frame)
    Eigen::Vector4d fkQ[4], fkE[4];        // sums: palm rotation offset from the nominal grasp; commanded -> FK
    Eigen::Vector3d fkTrueD[4];            // sim only: the simulator's palms in its box frame (sums)
    double rNominal[4][3];                 // the nominal grasp points (the NMPC's until the zeroing)
    for (int h = 0; h < 4; h++)
        for (int i = 0; i < 3; i++) rNominal[h][i] = nmpc.params().r[h][i];
    double uOk[2][3] = {};                 // last walking command sent by the NMPC (holds send 0, not stored)
    bool cmdLost = false;                  // ... too many: stop at the next cycle

    auto setStage = [&](Stage s) {
        stage = s;
        stageStart = ipc_coop_nmpc::coopNow();
        std::cout << "[coop] " << stageNames[s] << std::endl;
    };

    using clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(P.Ts));
    auto next = clock::now();

    while (!g_stop) {
        const double now = ipc_coop_nmpc::coopNow();
        if (g_badCommand && stage != DONE) {   // an invalid command was about to be sent (publish): stop
            std::printf("[coop] stopping after an invalid command (a bug): the robots stand still and hold\n");
            setStage(DONE);
        }

        // 1. Who is in CoopNMPC (fresh status)? Did someone press start?
        bool in[2];
        bool go = false;
        coopStatusIPC st[2] = {};
        for (int r = 0; r < 2; r++) {
            ipc_coop_nmpc::readStatus(r, st[r]);
            in[r] = st[r].in_coop_state == 1 && (now - st[r].stamp) < statusTimeoutS;
            go = go || (in[r] && st[r].go_request == 1);
            if (!in[r]) st[r].palm_valid = 0;          // stale palms are no measurement
        }
        const bool bothIn = in[0] && in[1];

        // 2. Measurement, as on hardware: pelvises (via the torsos) and box from motion capture,
        //    palms from each robot's forward kinematics placed with its measured pelvis.
        //    world = the simulator's truth: only for the log and the sim's own steps.
        if (!hardware) ipc_sim_multi_g1::readWorld(world);
        // The box is on the palms: sim, once its stand is released; hardware, once the operator
        // pressed start after taping it (GRASP and later).
        const bool boxOnPalms = hardware ? (stage == GRASP || stage == RUN) : world.grasp_active == 1;
        simWorldIPC meas = world;              // sim-only fields (forces, tape) come along; poses replaced
        std::string measWhy;
        bool measOk = measureFromMocap(mocap, mcfg, st, now, meas, measWhy);
        if (measOk) measOk = plausible(meas, mcfg, measWhy);
        for (int i = 0; i < 3; i++) {
            g_mocapLog.ageMs[i] = std::min(1e5, 1000 * mocap.age(mcfg.id[i], now));
            g_mocapLog.rejected[i] = mocap.body(mcfg.id[i]).rejected;
        }
        g_mocapLog.ok = measOk ? 1 : 0;
        fkPalmsToWorld(st, meas, g_fk);
        for (int h = 0; h < 4; h++) {
            if (!g_fk.valid[h]) continue;
            const Eigen::Quaterniond q(g_fk.rot[h]);
            for (int i = 0; i < 3; i++) meas.palm_pos[h][i] = g_fk.pos[h][i];
            meas.palm_quat[h][0] = q.w(); meas.palm_quat[h][1] = q.x();
            meas.palm_quat[h][2] = q.y(); meas.palm_quat[h][3] = q.z();
        }
        noise.apply(meas);
        if (measOk) measuredState(nmpc, meas, yawPrev, x, boxOnPalms ? scen.estimate() : std::string("box"));
        const simWorldIPC& logWorld = hardware ? meas : world;   // log columns "truth": the measurement on hardware

        // 3. Phase logic.
        if (stage == GRASP && !measOk) {
            // No good measurement before the run: hold (no walking, hands where they were
            // commanded) until it is back. A start waits for it.
            for (int r = 0; r < 2; r++) publish(r, COOP_PHASE_APPROACH, zero, hands[r]);
            if (now >= nextPrint) {
                std::printf("[coop] no measurement (%s): robots hold\n", measWhy.c_str());
                nextPrint = now + 1.0;
            }
        } else if (stage == WAIT) {
            for (int r = 0; r < 2; r++) publish(r, COOP_PHASE_WAIT, zero, hands[r]);
            if (bothIn) {                            // the carry pose needs no measurement
                setStage(APPROACH);
            } else if (bothIn && now >= nextPrint) {
                std::printf("[coop] both robots in CoopNMPC, waiting for the measurement: %s\n", measWhy.c_str());
                nextPrint = now + 1.0;
            }
        } else if (stage == APPROACH) {
            // Hands at the carry pose (relative to each pelvis): where the operator put them with the
            // up preset in Velocity (kept on entering CoopNMPC). The box is strapped on (sim: it waits
            // on its stand above the palms). Start (RB + A) waits for a good measurement of all
            // three bodies; sim: the stand is released and the tape sticks; then the zeroing (GRASP)
            // checks that the box is where the hands are.
            for (int r = 0; r < 2; r++) {
                carryPoseCommand(P, scen, r, hands[r]);
                publish(r, COOP_PHASE_APPROACH, zero, hands[r]);
            }
            if (!bothIn) {
                std::cout << "[coop] a robot left CoopNMPC" << std::endl;
                setStage(WAIT);
            } else if (go && now - stageStart >= approachMinS && measOk) {
                if (hardware) {
                    std::printf("[coop] start: box on the palms, zeroing the grasp\n");
                } else {
                    simRequestIPC req{};
                    ipc_sim_multi_g1::readRequest(req);
                    req.grasp_request = 1;            // sim: release the stand, stick the tape
                    ipc_sim_multi_g1::writeRequest(req);
                    std::printf("[coop] start: stand released, box on the palms, zeroing the grasp\n");
                }
                g_shadowHands[0] = hands[0];      // shadow: hold the hands as commanded now (never empty)
                g_shadowHands[1] = hands[1];
                g_shadowHandsSet = true;
                setStage(GRASP);
            } else if (go && now >= nextPrint) {
                std::printf("[coop] start pressed: %s\n", now - stageStart < approachMinS ? "hands still settling"
                                                                                         : measWhy.c_str());
                nextPrint = now + 1.0;
            }
        } else if (stage == GRASP) {
            // Box on the palms: keep the last approach targets while it settles, then start the NMPC.
            // (Re-commanding the measured box pose here would add the policy's palm tracking
            // bias every step: the box crept up 3.6 cm in 1 s that way.)
            for (int r = 0; r < 2; r++) publish(r, COOP_PHASE_APPROACH, zero, hands[r]);
            // Grasp zeroing: average where the commanded palms are on the box while it settles.
            if (boxOnPalms && measOk) {
                Eigen::Vector3d dp[4];
                Eigen::Quaterniond dq[4];
                graspOffsets(x, hands, scen, dp, dq);
                for (int k = 0; k < 4; k++) {
                    if (zeroN == 0) {
                        zeroP[k].setZero();
                        zeroQ[k].setZero();
                    }
                    Eigen::Vector4d qv(dq[k].w(), dq[k].x(), dq[k].y(), dq[k].z());
                    if (zeroN > 0 && qv.dot(zeroQ[k]) < 0) qv = -qv;    // q and -q: the same rotation
                    zeroP[k] += dp[k];
                    zeroQ[k] += qv;
                }
                zeroN++;
                // grasp_zero: fk: where each palm really is on the box (FK on the measured pelvis, in the
                // measured payload frame), its rotation from the nominal grasp, and the policy's error.
                const bool fkAll = g_fk.valid[0] && g_fk.valid[1] && g_fk.valid[2] && g_fk.valid[3];
                if (fkAll) {
                    const Eigen::Vector3d po(x[54], x[55], x[56]);
                    const Eigen::Matrix3d Ro = stateRot(x + 57);
                    auto addQ = [&](Eigen::Vector4d& sum, const Eigen::Matrix3d& R) {
                        const Eigen::Quaterniond q(R);
                        Eigen::Vector4d v(q.w(), q.x(), q.y(), q.z());
                        if (fkN > 0 && v.dot(sum) < 0) v = -v;          // q and -q: the same rotation
                        sum += v;
                    };
                    for (int h = 0; h < 4; h++) {
                        const int r = h / 2, side = h % 2, o = 6 + 12 * h;
                        if (fkN == 0) {
                            fkD[h].setZero(); fkB[h].setZero(); fkQ[h].setZero(); fkE[h].setZero(); fkTrueD[h].setZero();
                        }
                        // the palms as measured this cycle (FK on the mocap base; in sim tests also
                        // the injected noise and offsets): the same numbers the grasp monitor uses
                        const Eigen::Vector3d pm(meas.palm_pos[h][0], meas.palm_pos[h][1], meas.palm_pos[h][2]);
                        fkD[h] += Ro.transpose() * (pm - po);
                        const Eigen::Matrix3d Rnom = stateRot(x + o + 3) * palmTiltRot(side, scen.palmTilt(h));
                        addQ(fkQ[h], Rnom.transpose() * quatToRot(meas.palm_quat[h]));
                        // the same measured palm in this robot's heading frame (z from the floor), as
                        // the commands are: on hardware exactly g1_ctrl's FK palm (st[r].palm_pos)
                        const Eigen::Matrix3d RBr = rotZ(x[3 * r + 2]);
                        const Eigen::Vector3d fp = RBr.transpose() * (pm - Eigen::Vector3d(x[3 * r], x[3 * r + 1], 0.0));
                        const double* cp = hands[r].hand_pos + 3 * side;
                        const double* cq = hands[r].hand_quat + 4 * side;
                        fkB[h] += Eigen::Vector3d(fp[0] - cp[0], fp[1] - cp[1], fp[2] - cp[2]);
                        const Eigen::Matrix3d Rf = RBr.transpose() * quatToRot(meas.palm_quat[h]);
                        const Eigen::Matrix3d Rc = Eigen::Quaterniond(cq[0], cq[1], cq[2], cq[3]).normalized().toRotationMatrix();
                        addQ(fkE[h], Rc.transpose() * Rf);
                        if (!hardware)
                            fkTrueD[h] += quatToRot(world.box_quat).transpose() *
                                          (Eigen::Vector3d(world.palm_pos[h][0], world.palm_pos[h][1], world.palm_pos[h][2]) -
                                           Eigen::Vector3d(world.box_pos[0], world.box_pos[1], world.box_pos[2]));
                    }
                    fkN++;
                }
            }
            double slip;
            if (!hardware && world.grasp_active && boxDropped(nmpc.params(), world, slip)) {
                std::printf("[coop] the box fell while settling (%.2f m from the palms): stopping\n", slip);
                setStage(DONE);
            } else if (!bothIn) {
                setStage(DONE);
            } else if (boxOnPalms && now - stageStart >= settleS && (zeroN == 0 || (scen.graspZero() == "fk" && fkN == 0))) {
                if (now >= nextPrint) {
                    std::printf("[coop] no measurement to zero the grasp yet\n");
                    nextPrint = now + 1.0;
                }
            } else if (boxOnPalms && now - stageStart >= settleS) {
                // Grasp zeroing: the averaged offsets become part of every palm target. Too large: the
                // box is not where the hands are (placed wrong, or mocap offsets wrong): no start.
                double worstP = 0.0, worstDeg = 0.0;
                for (int k = 0; k < 4; k++) {
                    g_zero.p[k] = zeroP[k] / zeroN;
                    const Eigen::Vector4d qv = zeroQ[k].normalized();
                    g_zero.R[k] = Eigen::Quaterniond(qv[0], qv[1], qv[2], qv[3]).toRotationMatrix();
                    worstP = std::max(worstP, g_zero.p[k].norm());
                    worstDeg = std::max(worstDeg, Eigen::AngleAxisd(g_zero.R[k]).angle() * 180 / M_PI);
                }
                std::printf("[coop] grasp zeroed over %d samples (cm, payload frame | deg):", zeroN);
                for (int k = 0; k < 4; k++)
                    std::printf("  %s (%+.1f %+.1f %+.1f | %.1f)", k == 0 ? "1L" : k == 1 ? "1R" : k == 2 ? "2L" : "2R",
                                100 * g_zero.p[k].x(), 100 * g_zero.p[k].y(), 100 * g_zero.p[k].z(),
                                Eigen::AngleAxisd(g_zero.R[k]).angle() * 180 / M_PI);
                std::printf("%s\n", scen.graspZero() == "fk" ? "  (commanded palms, for comparison)" : "");
                // grasp_zero: fk: the measured grasp (FK + mocap) replaces the nominal one; the start check
                // uses it (how far each palm is from its nominal grasp).
                double dMeas[4][3];
                double worstZ = 0.0;                   // grasp_zero fk: largest vertical offset from nominal
                Eigen::Matrix3d fkRz[4], fkEb[4];
                Eigen::Vector3d fkBp[4];
                if (scen.graspZero() == "fk") {
                    worstP = worstDeg = 0.0;
                    double worstTrue = 0.0, worstBias = 0.0, worstBiasDeg = 0.0;
                    worstZ = 0.0;
                    std::printf("[coop] grasp measured (FK + mocap, %d samples): palm on the box - nominal grasp "
                                "(cm, payload frame | deg); policy error FK - command (cm | deg):\n", fkN);
                    for (int h = 0; h < 4; h++) {
                        const Eigen::Vector3d d = fkD[h] / fkN;
                        for (int i = 0; i < 3; i++) dMeas[h][i] = d[i];
                        const Eigen::Vector3d dd = d - Eigen::Vector3d(rNominal[h][0], rNominal[h][1], rNominal[h][2]);
                        const Eigen::Vector4d qz = fkQ[h].normalized(), qe = fkE[h].normalized();
                        fkRz[h] = Eigen::Quaterniond(qz[0], qz[1], qz[2], qz[3]).toRotationMatrix();
                        fkEb[h] = Eigen::Quaterniond(qe[0], qe[1], qe[2], qe[3]).toRotationMatrix();
                        fkBp[h] = fkB[h] / fkN;
                        const double az = Eigen::AngleAxisd(fkRz[h]).angle() * 180 / M_PI;
                        const double ae = Eigen::AngleAxisd(fkEb[h]).angle() * 180 / M_PI;
                        worstP = std::max(worstP, dd.norm());
                        worstZ = std::max(worstZ, std::fabs(dd.z()));
                        worstDeg = std::max(worstDeg, az);
                        worstBias = std::max(worstBias, fkBp[h].norm());
                        worstBiasDeg = std::max(worstBiasDeg, ae);
                        std::printf("[coop]   %s  grasp (%+.1f %+.1f %+.1f | %.1f)  policy error (%+.1f %+.1f %+.1f | %.1f)",
                                    h == 0 ? "1L" : h == 1 ? "1R" : h == 2 ? "2L" : "2R", 100 * dd.x(), 100 * dd.y(),
                                    100 * dd.z(), az, 100 * fkBp[h].x(), 100 * fkBp[h].y(), 100 * fkBp[h].z(), ae);
                        if (!hardware) {
                            const Eigen::Vector3d dt = fkTrueD[h] / fkN;
                            worstTrue = std::max(worstTrue, (d - dt).norm());
                            std::printf("  | sim truth (%+.1f %+.1f %+.1f), measured - truth %.2f cm",
                                        100 * (dt.x() - rNominal[h][0]), 100 * (dt.y() - rNominal[h][1]),
                                        100 * (dt.z() - rNominal[h][2]), 100 * (d - dt).norm());
                        }
                        std::printf("\n");
                    }
                    std::printf("[coop]   largest: grasp %.1f cm / %.1f deg from nominal; policy error %.1f cm / %.1f deg%s",
                                100 * worstP, worstDeg, 100 * worstBias, worstBiasDeg, hardware ? "\n" : "");
                    if (!hardware) std::printf("; measured vs sim truth %.2f cm\n", 100 * worstTrue);
                }
                if (worstP > scen.graspStartPosM() || worstDeg > scen.graspStartRotDeg() ||
                    (scen.graspZero() == "fk" && worstZ > scen.graspStartZM())) {
                    std::printf("[coop] NO START: a palm is %.1f cm (%.1f cm vertically) / %.0f deg from its nominal grasp "
                                "on the box (limit %.1f cm, %.1f cm vertically / %.0f deg). Check the box placement and the "
                                "mocap offsets.\n", 100 * worstP, 100 * worstZ, worstDeg, 100 * scen.graspStartPosM(),
                                100 * scen.graspStartZM(), scen.graspStartRotDeg());
                    setStage(DONE);
                } else {
                    g_zero.set = true;
                    if (scen.graspZero() == "fk") {
                        // The NMPC now holds the box where the palms really are; the hand commands take the
                        // policy's error off (GraspBias); the rotation offset stays in the palm targets.
                        nmpc.setGraspPoints(dMeas);
                        for (int h = 0; h < 4; h++) {
                            g_zero.p[h].setZero();
                            g_zero.R[h] = fkRz[h];
                            g_bias.p[h] = fkBp[h];
                            g_bias.E[h] = fkEb[h];
                        }
                        g_bias.set = true;
                        nmpc.projectToGrasp(x);        // this cycle's state on the measured grasps
                    }
                    logFile = logPath(std::string(hardware ? "hw_" : "sim_") + scen.name() +
                                      (realMocap && !hardware ? "_realmocap" : "") + (shadow ? "_shadow" : "") +
                                      (tag.empty() ? "" : "_" + tag));
                    g_shadowHands[0] = hands[0];   // shadow: the robots hold this (the zeroed grasp pose)
                    g_shadowHands[1] = hands[1];
                    // The scenario starts where the box is: its frame at the measured payload pose
                    // (x, y, yaw), the reference from the measured height (hardware: anywhere in the room).
                    const double yaw0 = std::atan2(x[57 + 1], x[57 + 0]);   // R(1,0), R(0,0) of the payload
                    scen.setStart(x[54], x[55], x[56], yaw0);
                    std::printf("[coop] scenario placed at the payload: (%.3f, %.3f), yaw %.1f deg, height %.3f m\n",
                                x[54], x[55], yaw0 * 180 / M_PI, x[56]);
                    if (scen.obstaclesFromMocap() && !latchObstacles(mocap, mcfg, scen, now)) {
                        setStage(DONE);                // no start: the robots stand and hold the hands
                    } else {
                        log.open(logFile, nh, simExtraNames());
                        scen.writeObstacleFile(logFile.substr(0, logFile.size() - 4) + "_obstacles.csv");
                        scen.writeLayoutFile(logFile.substr(0, logFile.size() - 4) + "_layout.csv", nmpc.params());
                        scen.resetSlots();
                        nmpc.reset();
                        tRun0 = now;
                        tRef = 0.0;
                        tLast = 0.0;
                        // Sim tests (scenario test_faults mocap_*): what OptiTrack could do to a body, timed
                        // from the start of the run.
                        for (const CoopScenario::Fault& f : scen.faults()) {
                            if (f.kind != "mocap_freeze" && f.kind != "mocap_jump") continue;
                            mocap.addTestFault(mcfg.id[f.body], tRun0 + f.t, tRun0 + f.t + f.duration, f.kind == "mocap_freeze",
                                               Eigen::Vector3d(f.kind == "mocap_jump" ? f.size : 0.0, 0.0, 0.0));
                        }
                        steps = 0;
                        solved = 0;
                        times.clear();
                        nextPrint = now;
                        setStage(RUN);
                    }
                }
            }
        } else if (stage == RUN) {
            const double t = now - tRun0;
            // Reference clock: with reference_pause it advances only while the box keeps up (top view, measured
            // box vs the reference at the clock); otherwise it is t.
            double refRate = 1.0;
            {
                double rNow[COOP_NREF];
                scen.reference(tRef, rNow);
                // Lag along the reference's direction of motion (top view); none while it stands still.
                const double vx = rNow[12], vy = rNow[13], v = std::hypot(vx, vy);
                const double err = (measOk && v > 0.01) ? std::max(0.0, ((rNow[0] - x[54]) * vx + (rNow[1] - x[55]) * vy) / v) : 0.0;
                const double rate = scen.referenceRate(err);
                refRate = rate;
                const double tRefOld = tRef;
                tRef += rate * std::max(0.0, t - tLast);
                if (scen.referencePauseOn() && (tRef - tRefOld) < 0.5 * (t - tLast) && now >= nextPrint) {
                    std::printf("[coop] t = %.1f s: box %.0f cm behind the reference: reference %s (its clock %.1f s)\n", t,
                                100 * err, rate == 0.0 ? "paused" : "slowed", tRef);
                    nextPrint = now + 1.0;
                }
                tLast = t;
                g_refTime = tRef;
            }
            const bool refDone = tRef >= scen.tsim();
            const bool refTimeout = scen.referencePauseOn() && t >= scen.tsim() + scen.referencePauseMaxExtraS();
            double slip = 0.0;
            const bool dropped = !hardware && boxDropped(nmpc.params(), world, slip);   // sim truth only
            if (!handsOkSet) {                 // first RUN cycle: the settled grasp commands
                handsOk[0] = hands[0];
                handsOk[1] = hands[1];
                handsOkSet = true;
            }
            // Mocap monitor: no fresh, plausible measurement this cycle -> hold; `cycles` in a row -> stop.
            measViolations = measOk ? 0 : measViolations + 1;
            const bool measLost = measViolations >= mcfg.cycles;
            // Grasp monitor (safety layer, independent of the NMPC): the rigid grasp constraints say
            // each palm is at p_o + R_o r_h with a fixed orientation. Compare the MEASURED palms with
            // where the constraints put them for the MEASURED payload (x is projected on the grasps).
            // A box sliding out of the hands, a torn tape or a bad measurement shows up here first.
            double gPos = 0.0, gRot = 0.0;
            palmError(x, meas, scen, PALM_CONTACT, gPos, gRot);
            const bool violated = measOk && scen.graspMonitorOn() &&
                                  (gPos > scen.graspMonitorPosM() || gRot > scen.graspMonitorRotDeg());
            if (measOk) graspViolations = violated ? graspViolations + 1 : 0;   // no news without a measurement
            const bool graspLost = graspViolations >= scen.graspMonitorCycles();
            if (!bothIn || refDone || refTimeout || dropped || graspLost || cmdLost || measLost) {
                if (!bothIn) std::cout << "[coop] a robot left CoopNMPC: stopping both" << std::endl;
                if (refTimeout && !refDone)
                    std::printf("[coop] t = %.1f s: the reference waited too long (its clock at %.1f of %.0f s): the box "
                                "is blocked; NMPC stopped, robots stand and hold the hands\n", t, tRef, scen.tsim());
                if (measLost)
                    std::printf("[coop] t = %.1f s: NO GOOD MEASUREMENT for %d cycles (%s): NMPC stopped, robots "
                                "stand and hold the hands\n", t, measViolations, measWhy.c_str());
                if (graspLost)
                    std::printf("[coop] t = %.1f s: GRASP CONSTRAINTS VIOLATED (a palm %.1f cm / %.0f deg from its "
                                "grasp, limit %.1f cm / %.0f deg): NMPC stopped, robots stand and hold the hands\n",
                                t, 100 * gPos, gRot, 100 * scen.graspMonitorPosM(), scen.graspMonitorRotDeg());
                if (dropped) std::printf("[coop] t = %.1f s: THE BOX FELL (%.2f m from the palms): stopping both\n", t, slip);
                if (graspLost || dropped || cmdLost || measLost) {
                    // Hold the last command sent while the grasp held, not the last one (which may
                    // already be chasing a falling box).
                    hands[0] = handsOk[0];
                    hands[1] = handsOk[1];
                }
                scen.reference(tRef, ref0);
                nmpc.barriers(x, obs, h.data());
                const std::vector<double> e = simExtras(logWorld, x, hands, nmpc.params());
                log.write(t, -1, 0.0, 0, x, nullptr, h.data(), 0.0, ref0, e.data());
                log.close();
                setStage(DONE);
            } else if (!measOk) {
                // No good measurement (mocap lost, jumped or implausible): hold, do not run the NMPC
                // on old or wrong poses. Resume when it is back.
                std::printf("[coop] t = %.1f s: %s: robots hold (%d/%d)\n", t, measWhy.c_str(), measViolations,
                            mcfg.cycles);
                for (int r = 0; r < 2; r++) {
                    hands[r] = handsOk[r];
                    publish(r, COOP_PHASE_RUN, zero, hands[r]);
                }
                scen.reference(tRef, ref0);
                nmpc.barriers(x, obs, h.data());
                const double u00[COOP_NU] = {};
                const std::vector<double> e = simExtras(logWorld, x, hands, nmpc.params());
                log.write(t, 5, 0.0, 0, x, u00, h.data(), 0.0, ref0, e.data());   // ok = 5: held, no measurement
            } else if (violated) {
                // Over the limit, not yet for long enough: pause (stand, hold the last good hands),
                // do not follow the measurement. Resume if the next cycle is back within the limit.
                std::printf("[coop] t = %.1f s: grasp off by %.1f cm / %.0f deg: pausing (%d/%d)\n", t, 100 * gPos,
                            gRot, graspViolations, scen.graspMonitorCycles());
                for (int r = 0; r < 2; r++) {
                    hands[r] = handsOk[r];
                    publish(r, COOP_PHASE_RUN, zero, hands[r]);
                }
                scen.reference(tRef, ref0);
                nmpc.barriers(x, obs, h.data());
                const double u00[COOP_NU] = {};
                const std::vector<double> e = simExtras(logWorld, x, hands, nmpc.params());
                log.write(t, 2, 0.0, 0, x, u00, h.data(), 0.0, ref0, e.data());   // ok = 2: paused by the monitor
            } else {
                // Steps 2-4 of Sec. 9.1: solve from the measurement, apply u*_0 and the hand
                // poses predicted for the next node.
                scen.referenceHorizon(tRef, P.Ts, P.N, refRate, ref);   // the horizon runs at the clock's rate
                if (scen.obstaclesFromMocap() && scen.obstaclesTracked())
                    updateTrackedObstacles(mocap, mcfg, scen, now);   // moving obstacles: latest mocap x, y
                scen.updateSlots(x, obs, nmpc.numSlots());   // nearest obstacles to the formation
                g_obsPar = obs;                        // for the log (simExtras)
                bool ok = true;
                double solveMs = 0.0;
                double x1[COOP_NX];
                if (g_cbfqpOnly) {
                    // pure reactive baseline: nominal controller + CBF-QP, no NMPC (time = nominal + QP)
                    const auto tq = std::chrono::steady_clock::now();
                    nominalInput(x, ref.data(), P, u0);
                    ok = ablationFilter(x, u0, obs);
                    solveMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tq).count();
                    if (!ok) std::printf("[ablation] t = %.1f s: CBF-QP failed: zero command\n", t);
                    nmpc.model(x, u0, x1);
                    ok = true;   // a failed QP already gives the zero command (stop); let it be sent
                } else if (g_kimLayered) {
                    // layered baseline: high-level CBF-QP -> safe payload reference -> NMPC without barriers
                    const auto tq = std::chrono::steady_clock::now();
                    double uh[COOP_NU];
                    nominalInput(x, ref.data(), P, uh);
                    if (!ablationFilter(x, uh, obs))
                        std::printf("[ablation] t = %.1f s: high-level CBF-QP failed: zero safe reference velocity\n", t);
                    std::vector<double> refSafe;
                    safeReferenceHorizon(x, uh, P.Ts, P.N, refSafe);
                    const double qpMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tq).count();
                    ok = nmpc.solve(x, refSafe, obs);
                    solveMs = qpMs + nmpc.lastSolveMs();
                    nmpc.firstInput(u0);
                    nmpc.predictedState(1, x1);
                } else {
                    ok = nmpc.solve(x, ref, obs);
                    solveMs = nmpc.lastSolveMs();
                    nmpc.firstInput(u0);
                    nmpc.predictedState(1, x1);
                }
                steps++;
                if (ok) solved++;
                times.push_back(solveMs);
                if (!g_cbfqpOnly && !g_kimLayered && !g_abl.qpName.empty()) {
                    // ablation baseline: filter the first input, hands from the model with the filtered input
                    if (!ablationFilter(x, u0, obs))
                        std::printf("[ablation] t = %.1f s: CBF-QP failed: zero command\n", t);
                    nmpc.model(x, u0, x1);
                }
                coopCommandIPC cand[2];        // the NMPC's command, checked before it is sent
                for (int r = 0; r < 2; r++) {
                    cand[r] = hands[r];
                    handCommand(x1, r, cand[r], scen, PALM_CONTACT);
                }
                applyTestFaults(scen, t, P.Ts, u0, cand);   // sim tests only (scenario test_faults)
                if (shadow && steps == 1) {
                    // Shadow: the frame check before anything moves. The first NMPC command should put
                    // each palm within ~1-2 cm of where it is held now (the zeroed grasp), and ask for
                    // small walking commands; a wrong frame shows up as a large difference here.
                    double worstP = 0.0, worstDeg = 0.0;
                    for (int r = 0; r < 2; r++)
                        for (int side = 0; side < 2; side++) {
                            const double* a = cand[r].hand_pos + 3 * side;
                            const double* b = g_shadowHands[r].hand_pos + 3 * side;
                            const double* qa = cand[r].hand_quat + 4 * side;
                            const double* qb = g_shadowHands[r].hand_quat + 4 * side;
                            worstP = std::max(worstP, std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) +
                                                                (a[2] - b[2]) * (a[2] - b[2])));
                            worstDeg = std::max(worstDeg, Eigen::Quaterniond(qa[0], qa[1], qa[2], qa[3]).normalized()
                                                              .angularDistance(Eigen::Quaterniond(qb[0], qb[1], qb[2], qb[3]).normalized()) * 180 / M_PI);
                        }
                    std::printf("[coop] SHADOW first command: palm targets within %.1f cm / %.1f deg of the held palms; "
                                "walking A (%.2f, %.2f, %.2f) B (%.2f, %.2f, %.2f)%s\n", 100 * worstP, worstDeg, u0[0], u0[1],
                                u0[2], u0[15], u0[16], u0[17],
                                worstP > 0.03 || worstDeg > 10 ? "  <-- LARGE: check frames and mocap offsets" : "  (ok)");
                }

                // Command monitor: a failed solve or an unsafe command is not sent; the robots hold
                // (no walking, hands at the last command sent). Too many in a row: stop for good.
                bool fatal = false;
                std::string why = ok ? std::string() : "NLP failed (" + nmpc.lastStatus() + ")";
                if (why.empty() && scen.commandMonitorOn()) why = commandProblem(u0, cand, uOk, handsOk, scen, P, fatal);
                if (why.empty()) {
                    cmdViolations = 0;
                    for (int r = 0; r < 2; r++) {
                        if (g_abl.cmdDelay > 0) {
                            // ablation: robot r gets this command cmdDelay steps later; until then the oldest
                            // queued one (at the start: hold where it is)
                            static std::deque<std::pair<std::array<double, 3>, coopCommandIPC>> q[2];
                            static coopCommandIPC holdHands[2];
                            static bool started[2] = {false, false};
                            if (!started[r]) { holdHands[r] = hands[r]; started[r] = true; }
                            q[r].push_back({{u0[15 * r], u0[15 * r + 1], u0[15 * r + 2]}, cand[r]});
                            hands[r] = cand[r];
                            if (static_cast<int>(q[r].size()) > g_abl.cmdDelay) {
                                holdHands[r] = q[r].front().second;
                                publish(r, COOP_PHASE_RUN, q[r].front().first.data(), q[r].front().second);
                                q[r].pop_front();
                            } else {
                                publish(r, COOP_PHASE_RUN, zero, holdHands[r]);
                            }
                            handsOk[r] = hands[r];
                            for (int i = 0; i < 3; i++) uOk[r][i] = u0[15 * r + i];
                            continue;
                        }
                        hands[r] = cand[r];
                        publish(r, COOP_PHASE_RUN, u0 + 15 * r, hands[r]);
                        handsOk[r] = hands[r]; // a safe command to fall back to
                        for (int i = 0; i < 3; i++) uOk[r][i] = u0[15 * r + i];
                    }
                } else {
                    cmdViolations++;
                    for (int i = 0; i < COOP_NU; i++) u0[i] = 0.0;   // what is applied: nothing
                    for (int r = 0; r < 2; r++) {
                        hands[r] = handsOk[r];
                        publish(r, COOP_PHASE_RUN, zero, hands[r]);
                    }
                    cmdLost = fatal || cmdViolations >= scen.commandCycles();
                    std::printf("[coop] t = %.1f s: COMMAND NOT SENT: %s: robots hold (%d/%d)%s\n", t, why.c_str(),
                                cmdViolations, scen.commandCycles(),
                                cmdLost ? ": NMPC stopped, robots stand and hold the hands" : "");
                }
                g_abl.wzPrev[0] = u0[2];      // the turn rates actually sent (0 when the monitor held the robots)
                g_abl.wzPrev[1] = u0[17];
                // log: measured state, applied input, barriers, model grasp residual, reference.
                // ok: 1 solved and sent, 0 failed (held), 3 solved but held by the command monitor
                double xp[COOP_NX];
                nmpc.model(x, u0, xp);
                nmpc.barriers(x, obs, h.data());
                scen.reference(tRef, ref0);
                const std::vector<double> e = simExtras(logWorld, x, hands, nmpc.params());
                log.write(t, !ok ? 0 : (why.empty() ? 1 : 3), solveMs, g_cbfqpOnly ? 0 : nmpc.lastIterations(), x, u0,
                          h.data(), nmpc.graspResidualInf(xp), ref0, e.data());
                if (now >= nextPrint) {
                    double hmin = 1e9;
                    for (double v : h) hmin = std::min(hmin, v);
                    double pe, re;
                    palmError(x, logWorld, scen, PALM_CONTACT, pe, re);
                    std::printf("t = %5.1f s | solve %4.0f ms | min h = %+.3f | payload (%.2f, %.2f, %.3f) | "
                                "bases (%.2f, %.2f) (%.2f, %.2f) | palm err %.1f cm%s\n",
                                t, solveMs, hmin, x[54], x[55], x[56], x[0], x[1], x[3], x[4], 100 * pe,
                                scen.referencePauseOn() ? (" | reference clock " + std::to_string(tRef).substr(0, 5) + " s").c_str() : "");
                    nextPrint = now + 2.0;
                }
            }
        } else {  // DONE: stand still, hands hold the last command
            for (int r = 0; r < 2; r++) publish(r, COOP_PHASE_DONE, zero, hands[r]);
            if (!logFile.empty() && steps > 0) {
                std::vector<double> sorted = times;
                std::sort(sorted.begin(), sorted.end());
                double mean = 0.0;
                for (double v : times) mean += v;
                mean /= times.size();
                std::printf("\nSolved %d/%d NLPs | median %.0f ms, mean %.0f ms, max %.0f ms\n",
                            solved, steps, sorted[sorted.size() / 2], mean, sorted.back());
                double goal[COOP_NREF];
                scen.reference(1e9, goal);
                std::printf("final payload (%.3f, %.3f, %.3f), goal (%.2f, %.2f, %.2f)\n", x[54], x[55], x[56],
                            goal[0], goal[1], goal[2]);
                std::cout << "Log: " << logFile << std::endl;
                steps = 0;
            }
        }

        // 4. Fixed 10 Hz schedule; a slow solve just starts the next step at once.
        next += period;
        const auto tNow = clock::now();
        if (next < tNow) next = tNow;
        std::this_thread::sleep_until(next);
    }

    // Ctrl+C: tell both robots to stand still, then remove the block.
    for (int r = 0; r < 2; r++) publish(r, COOP_PHASE_DONE, zero, hands[r]);
    log.close();
    std::cout << "\n[coop] stopped" << std::endl;
    usleep(200000);
    ipc_coop_nmpc::closeCoopIPC();
    ipc_coop_nmpc::unlinkCoopIPC();
    ipc_sim_multi_g1::closeSimDataIPC();
    return 0;
}

int main(int argc, char** argv)
{
    // One thread for BLAS / OpenMP: with the default (all cores) every IPOPT iteration
    // was twice as slow (thread start-up costs more than the small factorizations gain).
    // The libraries read these variables when they load, so restart this program once with them set.
    if (std::getenv("OPENBLAS_NUM_THREADS") == nullptr) {
        setenv("OPENBLAS_NUM_THREADS", "1", 1);
        setenv("OMP_NUM_THREADS", "1", 1);
        // The real path of this program (not /proc/self/exe, which would rename the process "exe").
        char self[4096];
        const ssize_t n = readlink("/proc/self/exe", self, sizeof(self) - 1);
        if (n > 0) {
            self[n] = '\0';
            execv(self, argv);
        }
        std::cerr << "warning: could not restart with single-threaded BLAS" << std::endl;
    }

    bool ideal = false;
    std::string linearSolver = "ma57";
    std::string scenario = "advisor";
    std::string estimate;                 // empty: the scenario's payload_estimate
    std::string tag;                      // added to the log name
    std::string solverName = "./g1_coop_nmpc";   // --solver (ablations, sim only)
    MeasNoise noise;
    bool hardware = false;                // --hardware: no simulator, the real robots and OptiTrack
    bool shadow = false;                  // --shadow: compute and log, the robots only hold
    bool realMocap = false;               // --real-mocap: sim robots, real OptiTrack (calibrated offsets)
    const char* usage =
        "Usage: ./g1_coop_nmpc [--ideal] [--scenario NAME] [--mumps] [--estimate box|palms|hybrid] [--tag NAME]\n"
        "  sim ablations: [--solver NAME] [--qp NAME_qp [--qp-iters n]] [--cbfqp-only | --kim-layered] [--cmd-delay STEPS]\n"
        "  [--hardware]  real robots and OptiTrack (no simulator; mocap offsets of config/mocap.yaml)\n"
        "  [--shadow]    everything runs and is logged, but the robots only hold (frame check)\n"
        "  [--real-mocap] simulator robots with the real OptiTrack (calibrated offsets): rehearsal, with --shadow\n"
        "  sim measurement noise (standard deviations):\n"
        "  [--noise-palm CM] [--noise-palm-bias CM] [--noise-base CM] [--noise-base-yaw DEG]\n"
        "  [--noise-box CM] [--noise-box-rot DEG] [--seed N]";
    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        const bool hasValue = i + 1 < argc;
        if (arg == "--ideal") ideal = true;
        else if (arg == "--mumps") linearSolver = "mumps";
        else if (arg == "--scenario" && hasValue) scenario = argv[++i];
        else if (arg == "--estimate" && hasValue) estimate = argv[++i];
        else if (arg == "--tag" && hasValue) tag = argv[++i];
        else if (arg == "--hardware") hardware = true;
        else if (arg == "--solver" && hasValue) solverName = argv[++i];
        else if (arg == "--qp" && hasValue) g_abl.qpName = argv[++i];
        else if (arg == "--qp-iters" && hasValue) g_abl.qpIters = std::atoi(argv[++i]);
        else if (arg == "--cmd-delay" && hasValue) g_abl.cmdDelay = std::atoi(argv[++i]);
        else if (arg == "--cbfqp-only") g_cbfqpOnly = true;
        else if (arg == "--kim-layered") g_kimLayered = true;
        else if (arg == "--dwz-max" && hasValue) g_abl.dwzMax = std::atof(argv[++i]);
        else if (arg == "--shadow") shadow = true;
        else if (arg == "--real-mocap") realMocap = true;
        else if (arg == "--noise-palm" && hasValue) noise.palmM = std::atof(argv[++i]) / 100.0;
        else if (arg == "--noise-palm-bias" && hasValue) noise.palmBiasM = std::atof(argv[++i]) / 100.0;
        else if (arg == "--noise-base" && hasValue) noise.baseM = std::atof(argv[++i]) / 100.0;
        else if (arg == "--noise-base-yaw" && hasValue) noise.baseYawRad = std::atof(argv[++i]) * M_PI / 180.0;
        else if (arg == "--noise-box" && hasValue) noise.boxM = std::atof(argv[++i]) / 100.0;
        else if (arg == "--noise-box-rot" && hasValue) noise.boxRotRad = std::atof(argv[++i]) * M_PI / 180.0;
        else if (arg == "--seed" && hasValue) noise.seed = static_cast<unsigned>(std::atoi(argv[++i]));
        else {
            std::cerr << "Unknown option " << arg << std::endl << usage << std::endl;
            return 1;
        }
    }
    noise.init();
    // A name means nmpc/scenarios/NAME.yaml; anything ending in .yaml is used as a path.
    if (scenario.size() < 5 || scenario.substr(scenario.size() - 5) != ".yaml") {
        scenario = std::string(SCENARIO_DIR) + "/" + scenario + ".yaml";
    }

    CoopScenario scen(scenario, defaultCoopNMPCParams().po0);
    if (g_kimLayered && (g_abl.qpName.empty() || g_cbfqpOnly)) {
        std::cerr << "--kim-layered needs --qp NAME_qp (and a solver without barriers, e.g. --solver abl/abl_dall)" << std::endl;
        return 1;
    }
    if (g_cbfqpOnly && g_abl.qpName.empty()) {
        std::cerr << "--cbfqp-only needs --qp NAME_qp (the CBF-QP filter)" << std::endl;
        return 1;
    }
    if (hardware && (solverName != "./g1_coop_nmpc" || !g_abl.qpName.empty() || g_abl.cmdDelay > 0 || g_cbfqpOnly || g_kimLayered || g_abl.dwzMax > 0)) {
        std::cerr << "--solver, --qp and --cmd-delay are simulation ablations: not with --hardware" << std::endl;
        return 1;
    }
    CoopNMPC nmpc(solverName + "_nlp.so", solverName + "_funcs.so", linearSolver);
    ablationLoadQp();
    if (g_abl.cmdDelay > 0) std::printf("[ablation] command delay %d steps (%d ms)\n", g_abl.cmdDelay, 100 * g_abl.cmdDelay);
    if (!estimate.empty()) {
        if (estimate != "box" && estimate != "palms" && estimate != "hybrid") {
            std::cerr << "--estimate must be box, palms or hybrid" << std::endl;
            return 1;
        }
        scen.setEstimate(estimate);
    }
    if (ideal) {
        return runIdeal(nmpc, scen);
    }
    std::printf("Payload estimate: %s | palms: forward kinematics (g1_ctrl) + pelvis pose\n", scen.estimate().c_str());
    if (noise.on()) {
        std::printf("Measurement noise (1 sigma): palm %.1f cm + bias %.1f cm (per palm, fixed) | "
                    "base %.1f cm, %.1f deg | box %.1f cm, %.1f deg | seed %u\n",
                    100 * noise.palmM, 100 * noise.palmBiasM, 100 * noise.baseM, noise.baseYawRad * 180 / M_PI,
                    100 * noise.boxM, noise.boxRotRad * 180 / M_PI, noise.seed);
        for (int hh = 0; hh < 4; hh++)
            std::printf("  palm %d bias (%+.1f, %+.1f, %+.1f) cm\n", hh, 100 * noise.bias[hh][0],
                        100 * noise.bias[hh][1], 100 * noise.bias[hh][2]);
    }
    if (hardware && scen.commandMonitorLoosened()) {
        std::cerr << "--hardware: this scenario loosens the command monitor beyond the hardware maximum (off, a palm limit "
                     "above its default, or a walking step above 0.5 / 0.5 m/s, 0.7 rad/s): sim tests only" << std::endl;
        return 1;
    }
    if (hardware && (noise.on() || !scen.faults().empty())) {
        std::cerr << "--hardware: no measurement noise or test faults (sim tests only)" << std::endl;
        return 1;
    }
    if (realMocap && !hardware && !shadow) {
        std::cerr << "--real-mocap in the simulator only with --shadow (the sim robots are not where the real ones are)"
                  << std::endl;
        return 1;
    }
    return runSim(nmpc, scen, noise, tag, hardware, shadow, realMocap);
}
