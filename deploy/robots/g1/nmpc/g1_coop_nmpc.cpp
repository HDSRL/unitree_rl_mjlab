// g1_coop_nmpc: the coordinator. Runs the advisor's centralized kinematic CBF-NMPC for two
// G1s carrying one box (main_g1_coop_nmpc.m) and sends each robot its commands.
//
//   ./g1_coop_nmpc [--scenario NAME] [--mumps]
//       Two-G1 simulation (unitree_mujoco_multi with scene_two_g1_coop.xml): measures the
//       pelvis and box poses from the simulator ("sim mocap"), runs the NMPC at 10 Hz and
//       writes each robot's command to shared memory for its g1_ctrl (state CoopNMPC).
//   ./g1_coop_nmpc --ideal [--scenario NAME] [--mumps]
//       Exact replay of main_g1_coop_nmpc.m: ideal WBC tracking (plant = Fd) plus projection
//       onto the grasp manifold. Used to check this C++ port against the MATLAB run.
//
// IPOPT uses MA57 (--mumps: MUMPS, what the MATLAB run used).
// --scenario: nmpc/scenarios/NAME.yaml (obstacles, payload waypoints, run length), or a path to
// a .yaml file. Default: advisor (the scenario of g1_params.m). In the sim, start the matching
// scene: src/assets/robots/unitree_g1/xmls/scene_two_g1_coop_NAME.xml.
// Run from deploy/robots/g1/build (the .so files are there). Logs go to
// deploy/robots/g1/log/coop_nmpc/. Plot a log with nmpc/matlab/plot_coop_nmpc_log.m.
// Procedure and phases: doc/coop_nmpc.md.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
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

// Step 1 of Sec. 9.1: measured bases (pelvis x, y, yaw) and box pose, then the hands are put
// on the rigid grasps (projectToGrasp). yawPrev keeps each yaw continuous (no jump at +-pi),
// so the warm start never sees a 2 pi step.
static void measuredState(const CoopNMPC& nmpc, const simWorldIPC& w, double yawPrev[2], double x[COOP_NX])
{
    for (int i = 0; i < COOP_NX; i++) x[i] = 0.0;
    for (int r = 0; r < 2; r++) {
        const double yaw = yawPrev[r] + wrapToPi(quatYaw(w.pelvis_quat[r]) - yawPrev[r]);
        yawPrev[r] = yaw;
        x[3 * r + 0] = w.pelvis_pos[r][0];
        x[3 * r + 1] = w.pelvis_pos[r][1];
        x[3 * r + 2] = yaw;
    }
    const Eigen::Matrix3d Ro = quatToRot(w.box_quat);
    for (int i = 0; i < 3; i++) x[54 + i] = w.box_pos[i];
    for (int col = 0; col < 3; col++)
        for (int row = 0; row < 3; row++) x[57 + 3 * col + row] = Ro(row, col);
    nmpc.projectToGrasp(x);
}

// The policy's palm command for robot r from a state x of the NMPC (Sec. 2.1 / 9.1 step 3):
// the hand pose relative to that state's pelvis, in the heading frame (yaw only),
// with the height measured from the floor (the policy's hand_pose_command frame).
// MATLAB hand h = 2r + side; left = side 0.
static void handCommand(const double x[COOP_NX], int r, coopCommandIPC& cmd)
{
    const double psi = x[3 * r + 2];
    const Eigen::Matrix3d RB = rotZ(psi);
    const Eigen::Vector3d pB(x[3 * r], x[3 * r + 1], 0.0);
    for (int side = 0; side < 2; side++) {
        const int h = 2 * r + side;
        const int o = 6 + 12 * h;
        const Eigen::Vector3d pH(x[o], x[o + 1], x[o + 2]);
        const Eigen::Vector3d xi = RB.transpose() * (pH - pB);   // z stays the height above the floor
        for (int i = 0; i < 3; i++) cmd.hand_pos[3 * side + i] = xi[i];
        const Eigen::Quaterniond q(RB.transpose() * stateRot(x + o + 3));
        cmd.hand_quat[4 * side + 0] = q.w();
        cmd.hand_quat[4 * side + 1] = q.x();
        cmd.hand_quat[4 * side + 2] = q.y();
        cmd.hand_quat[4 * side + 3] = q.z();
    }
}

// Largest palm error to the grasp points of the measured state x (sim palms), [m] and [deg].
static void palmError(const double x[COOP_NX], const simWorldIPC& w, double& posErr, double& rotErrDeg)
{
    posErr = 0.0;
    rotErrDeg = 0.0;
    for (int h = 0; h < 4; h++) {
        const int o = 6 + 12 * h;
        const Eigen::Vector3d d(w.palm_pos[h][0] - x[o], w.palm_pos[h][1] - x[o + 1], w.palm_pos[h][2] - x[o + 2]);
        posErr = std::max(posErr, d.norm());
        const Eigen::AngleAxisd e(quatToRot(w.palm_quat[h]).transpose() * stateRot(x + o + 3));
        rotErrDeg = std::max(rotErrDeg, std::fabs(e.angle()) * 180.0 / M_PI);
    }
}

// Extra log columns of sim runs (see plot_coop_nmpc_log.m, figure 6).
static std::vector<std::string> simExtraNames()
{
    std::vector<std::string> n = {"vmeas_1x", "vmeas_1y", "wmeas_1z", "vmeas_2x", "vmeas_2y", "wmeas_2z"};
    for (const char* h : {"1L", "1R", "2L", "2R"})
        for (const char* a : {"x", "y", "z"}) n.push_back(std::string("palm_") + h + "_" + a);
    n.push_back("box_tilt_deg");
    n.push_back("pelvis_z_1");
    n.push_back("pelvis_z_2");
    // Arms: the palm pose commanded to the policy (pelvis heading frame, height above the floor)
    // and the palm pose reached, measured in the same frame.
    for (const char* h : {"1L", "1R", "2L", "2R"}) {
        for (const char* kind : {"cmd", "meas"}) {
            for (const char* a : {"x", "y", "z", "qw", "qx", "qy", "qz"}) {
                n.push_back(std::string(kind) + "_" + h + "_" + a);
            }
        }
    }
    return n;
}

static std::vector<double> simExtras(const simWorldIPC& w, const double x[COOP_NX], const coopCommandIPC hands[2])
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
    return e;
}

static void publish(int r, int phase, const double vel[3], const coopCommandIPC& hands)
{
    coopCommandIPC cmd = hands;
    cmd.phase = phase;
    for (int i = 0; i < 3; i++) cmd.vel[i] = vel[i];
    cmd.stamp = ipc_coop_nmpc::coopNow();
    ipc_coop_nmpc::writeCommand(r, cmd);
}

static int runSim(CoopNMPC& nmpc, CoopScenario& scen)
{
    const CoopNMPCParams& P = nmpc.params();
    const int nh = nmpc.numBarriers();
    const double approachMinS = 5.0;      // hands need ~2.5 s to reach the grasp poses
    const double graspTolM = 0.03;        // palms this close to the grasp points before welding
    const double graspTolDeg = 15.0;
    const double graspWaitMaxS = 10.0;    // weld anyway after this long (with a warning)
    const double settleS = 1.0;           // after the weld: hold, let the box settle
    const double statusTimeoutS = 0.5;    // a g1_ctrl that stops reporting has left

    if (!ipc_sim_multi_g1::initSimDataIPC(false)) {
        std::cerr << "Start the simulator first (unitree_mujoco_multi -s .../scene_two_g1_coop.xml)" << std::endl;
        return 1;
    }
    simWorldIPC world{};
    ipc_sim_multi_g1::readWorld(world);
    if (!world.has_box) {
        std::cerr << "The simulator scene has no payload box: use scene_two_g1_coop.xml" << std::endl;
        return 1;
    }
    if (!ipc_coop_nmpc::initCoopIPC(true)) {
        return 1;
    }
    std::signal(SIGINT, onSigint);
    std::cout << "Coordinator ready. In both g1_ctrl: Velocity, then RB + X (CoopNMPC). "
              << "Then RB + A to grasp the box and start." << std::endl;

    enum Stage { WAIT, APPROACH, GRASP, RUN, DONE };
    const char* stageNames[] = {"WAIT", "APPROACH", "GRASP (settling)", "RUN", "DONE"};
    Stage stage = WAIT;
    double stageStart = ipc_coop_nmpc::coopNow();
    double goSince = -1.0;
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
    double nextPrint = 0.0;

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

        // 1. Who is in CoopNMPC (fresh status)? Did someone press start?
        bool in[2];
        bool go = false;
        for (int r = 0; r < 2; r++) {
            coopStatusIPC st{};
            ipc_coop_nmpc::readStatus(r, st);
            in[r] = st.in_coop_state == 1 && (now - st.stamp) < statusTimeoutS;
            go = go || (in[r] && st.go_request == 1);
        }
        const bool bothIn = in[0] && in[1];

        // 2. Measurement: bases and box from the simulator, hands on the grasps.
        ipc_sim_multi_g1::readWorld(world);
        measuredState(nmpc, world, yawPrev, x);

        // 3. Phase logic.
        if (stage == WAIT) {
            for (int r = 0; r < 2; r++) publish(r, COOP_PHASE_WAIT, zero, hands[r]);
            if (bothIn) setStage(APPROACH);
        } else if (stage == APPROACH) {
            // Hands to the grasp points of the box on its stand, relative to each measured pelvis.
            for (int r = 0; r < 2; r++) {
                handCommand(x, r, hands[r]);
                publish(r, COOP_PHASE_APPROACH, zero, hands[r]);
            }
            if (!bothIn) {
                std::cout << "[coop] a robot left CoopNMPC" << std::endl;
                setStage(WAIT);
            } else if (go && now - stageStart >= approachMinS) {
                if (goSince < 0.0) goSince = now;
                double pe, re;
                palmError(x, world, pe, re);
                const bool close = pe < graspTolM && re < graspTolDeg;
                if (close || now - goSince > graspWaitMaxS) {
                    std::printf("[coop] grasp: palms within %.1f cm / %.1f deg of the grasp points%s\n",
                                100 * pe, re, close ? "" : "  (WARNING: tolerance not met, welding anyway)");
                    simRequestIPC req{};
                    ipc_sim_multi_g1::readRequest(req);
                    req.grasp_request = 1;
                    ipc_sim_multi_g1::writeRequest(req);
                    setStage(GRASP);
                } else if (now >= nextPrint) {
                    std::printf("[coop] waiting for the palms: %.1f cm / %.1f deg from the grasp points\n", 100 * pe, re);
                    nextPrint = now + 1.0;
                }
            } else if (go && now >= nextPrint) {
                std::printf("[coop] start pressed, hands still moving (%.1f s)\n", now - stageStart);
                nextPrint = now + 1.0;
            }
        } else if (stage == GRASP) {
            // Box welded: keep the last approach targets while it settles, then start the NMPC.
            // (Re-commanding the measured box pose here would add the policy's palm tracking
            // bias every step: the box crept up 3.6 cm in 1 s that way.)
            for (int r = 0; r < 2; r++) publish(r, COOP_PHASE_APPROACH, zero, hands[r]);
            if (!bothIn) {
                setStage(DONE);
            } else if (world.grasp_active && now - stageStart >= settleS) {
                logFile = logPath("sim_" + scen.name());
                log.open(logFile, nh, simExtraNames());
                scen.writeObstacleFile(logFile.substr(0, logFile.size() - 4) + "_obstacles.csv");
                scen.resetSlots();
                nmpc.reset();
                tRun0 = now;
                steps = 0;
                solved = 0;
                times.clear();
                nextPrint = now;
                setStage(RUN);
            }
        } else if (stage == RUN) {
            const double t = now - tRun0;
            if (!bothIn || t >= scen.tsim()) {
                if (!bothIn) std::cout << "[coop] a robot left CoopNMPC: stopping both" << std::endl;
                scen.reference(t, ref0);
                nmpc.barriers(x, obs, h.data());
                const std::vector<double> e = simExtras(world, x, hands);
                log.write(t, -1, 0.0, 0, x, nullptr, h.data(), 0.0, ref0, e.data());
                log.close();
                setStage(DONE);
            } else {
                // Steps 2-4 of Sec. 9.1: solve from the measurement, apply u*_0 and the hand
                // poses predicted for the next node.
                scen.referenceHorizon(t, P.Ts, P.N, ref);
                scen.updateSlots(x, obs);              // nearest obstacles to the formation
                const bool ok = nmpc.solve(x, ref, obs);
                steps++;
                if (ok) solved++;
                else std::printf("[coop] t = %.1f s: NLP failed (%s): zero command\n", t, nmpc.lastStatus().c_str());
                times.push_back(nmpc.lastSolveMs());
                nmpc.firstInput(u0);
                double x1[COOP_NX];
                nmpc.predictedState(1, x1);
                for (int r = 0; r < 2; r++) {
                    handCommand(x1, r, hands[r]);
                    publish(r, COOP_PHASE_RUN, u0 + 15 * r, hands[r]);
                }
                // log: measured state, applied input, barriers, model grasp residual, reference
                double xp[COOP_NX];
                nmpc.model(x, u0, xp);
                nmpc.barriers(x, obs, h.data());
                scen.reference(t, ref0);
                const std::vector<double> e = simExtras(world, x, hands);
                log.write(t, ok ? 1 : 0, nmpc.lastSolveMs(), nmpc.lastIterations(), x, u0, h.data(),
                          nmpc.graspResidualInf(xp), ref0, e.data());
                if (now >= nextPrint) {
                    double hmin = 1e9;
                    for (double v : h) hmin = std::min(hmin, v);
                    double pe, re;
                    palmError(x, world, pe, re);
                    std::printf("t = %5.1f s | solve %4.0f ms | min h = %+.3f | payload (%.2f, %.2f, %.3f) | "
                                "bases (%.2f, %.2f) (%.2f, %.2f) | palm err %.1f cm\n",
                                t, nmpc.lastSolveMs(), hmin, x[54], x[55], x[56], x[0], x[1], x[3], x[4], 100 * pe);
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
    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        if (arg == "--ideal") ideal = true;
        else if (arg == "--mumps") linearSolver = "mumps";
        else if (arg == "--scenario" && i + 1 < argc) scenario = argv[++i];
        else {
            std::cerr << "Unknown option " << arg << std::endl;
            std::cerr << "Usage: ./g1_coop_nmpc [--ideal] [--scenario NAME] [--mumps]" << std::endl;
            return 1;
        }
    }
    // A name means nmpc/scenarios/NAME.yaml; anything ending in .yaml is used as a path.
    if (scenario.size() < 5 || scenario.substr(scenario.size() - 5) != ".yaml") {
        scenario = std::string(SCENARIO_DIR) + "/" + scenario + ".yaml";
    }

    CoopNMPC nmpc("./g1_coop_nmpc_nlp.so", "./g1_coop_nmpc_funcs.so", linearSolver);
    CoopScenario scen(scenario, nmpc.params().po0);
    if (ideal) {
        return runIdeal(nmpc, scen);
    }
    return runSim(nmpc, scen);
}
