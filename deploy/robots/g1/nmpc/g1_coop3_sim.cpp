// g1_coop3_sim: the 3-robot coordinator, SIMULATION ONLY (3-robot milestone, branch ablations_ral).
// Three G1s carry a triangular board (coop_geom_n.hpp, R = 3) in unitree_mujoco_multi3 with g1_ctrl3 --robot a|b|c.
// A lean version of g1_coop_nmpc for the simulator: the same NMPC formulation (g1_coop_nmpc_formulation_n --robots 3),
// the same command interface to the policies (IPC_coop_nmpc, 3 slots, block ..._r3) and the same start-up, but it
// measures from the simulator's ground truth (pelvis and board poses, palm poses) instead of motion capture + forward
// kinematics, and keeps only the essential safety layers (command monitor, grasp monitor, board drop).
//
//   ./g1_coop3_sim --scenario NAME [--solver n/g1_coop3_N10] [--tag T]
//
// Stages (the operator's buttons as in the two-robot run, see coop3_sim_test.sh):
//   WAIT      until all three robots are in CoopNMPC (RB + X); they stand, hands stay
//   APPROACH  hands at the carry pose; start (RB + A on any robot): the stand is released, the tape sticks
//   GRASP     the board settles on the palms, hands hold the last targets; then the grasp zeroing: each palm's pose on
//             the board (grasp points for the NMPC, rotation offsets) and each policy's steady palm tracking error
//             (forward kinematics - command, heading frame), averaged over the last 0.5 s
//   RUN       the NMPC at 10 Hz; palm targets from the predicted next node (hands on the measured grasps), minus the
//             policy error, so the first command equals the one already being sent (no jump)
//   DONE      stand still, hands hold
// Log: deploy/robots/g1/log/coop_nmpc/sim3_<scenario>[_tag]_<date>.csv (one row per NMPC step).

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>
#include <casadi/casadi.hpp>

#include "CoopScenario.hpp"
#include "IPC_coop_nmpc.hpp"
#include "IPC_sim_structs_multi_g1.hpp"
#include "coop_geom_n.hpp"

static volatile std::sig_atomic_t g_stop = 0;
static void onSigint(int) { g_stop = 1; }

static Eigen::Matrix3d rotOf(const double* v)
{
    Eigen::Matrix3d R;
    for (int c = 0; c < 3; c++)
        for (int r = 0; r < 3; r++) R(r, c) = v[3 * c + r];
    return R;
}
static void putRot(const Eigen::Matrix3d& R, double* v)
{
    for (int c = 0; c < 3; c++)
        for (int r = 0; r < 3; r++) v[3 * c + r] = R(r, c);
}
static Eigen::Matrix3d rotZ(double a) { return Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()).toRotationMatrix(); }
static Eigen::Matrix3d quatRot(const double q[4]) { return Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized().toRotationMatrix(); }
static double yawOf(const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); }
static double wrapToPi(double a) { while (a > M_PI) a -= 2 * M_PI; while (a < -M_PI) a += 2 * M_PI; return a; }
static Eigen::Matrix3d palmTilt(int side, double tilt)   // the carry pose's palm tilt (g1_coop_nmpc palmTiltRot)
{
    return Eigen::AngleAxisd(side == 0 ? -tilt : tilt, Eigen::Vector3d::UnitX()).toRotationMatrix();
}

// The N-robot NMPC from the generated .so (same IPOPT options and warm start as CoopNMPC).
struct NmpcN
{
    CoopGeom G;
    int nx, nu, N, K, nz;
    casadi::Function solver, Fd;
    std::vector<double> lbg, ubg, xSol, uSol, lam, uPrev;
    bool first = true;
    double solveMs = 0.0;

    NmpcN(const std::string& name, const CoopGeom& g, const CoopNMPCParams& P) : G(g)
    {
        nx = G.nx();
        nu = G.nu();
        Fd = casadi::external("Fd", name + "_funcs.so");
        std::vector<casadi::DM> b = casadi::external("nlp_bounds", name + "_funcs.so")(std::vector<casadi::DM>{});
        lbg = b[0].nonzeros();
        ubg = b[1].nonzeros();
        casadi::Dict o;
        o["print_time"] = false;
        o["error_on_fail"] = false;
        o["ipopt.print_level"] = 0;
        o["ipopt.sb"] = "yes";
        o["ipopt.max_iter"] = P.ipoptMaxIter;
        o["ipopt.tol"] = P.ipoptTol;
        o["ipopt.acceptable_tol"] = 1e-10;
        o["ipopt.acceptable_iter"] = 1000;
        o["ipopt.warm_start_init_point"] = "yes";
        o["ipopt.mu_init"] = 1e-4;
        o["ipopt.warm_start_bound_push"] = 1e-6;
        o["ipopt.warm_start_mult_bound_push"] = 1e-6;
        o["ipopt.linear_solver"] = "ma57";
        solver = casadi::nlpsol("solver", "ipopt", name + "_nlp.so", o);
        nz = static_cast<int>(solver.nnz_in("x0"));
        N = (nz - nx) / (nx + nu);
        K = (static_cast<int>(solver.nnz_in("p")) - (nx + nu + COOP_NREF * (N + 1))) / COOP_NOBS_PAR;
        if (nx * (N + 1) + nu * N != nz || K < 0) {
            std::cerr << "solver " << name << " does not match " << G.R << " robots" << std::endl;
            exit(1);
        }
        xSol.assign(nx * (N + 1), 0.0);
        uSol.assign(nu * N, 0.0);
        lam.assign(lbg.size(), 0.0);
        uPrev.assign(nu, 0.0);
        std::printf("[coop3] NMPC %s: %d robots, %d variables, %zu constraints, N = %d, %d obstacle slots\n", name.c_str(),
                    G.R, nz, lbg.size(), N, K);
    }
    bool solve(const std::vector<double>& x, const std::vector<double>& ref, const std::vector<double>& obs)
    {
        std::vector<double> z0(nz);
        for (int k = 0; k <= N; k++)
            for (int i = 0; i < nx; i++) z0[nx * k + i] = (first || k == 0) ? x[i] : xSol[nx * std::min(k + 1, N) + i];
        for (int k = 0; k < N; k++)
            for (int i = 0; i < nu; i++) z0[nx * (N + 1) + nu * k + i] = first ? 0.0 : uSol[nu * std::min(k + 1, N - 1) + i];
        first = false;
        std::vector<double> p(x);
        p.insert(p.end(), uPrev.begin(), uPrev.end());
        p.insert(p.end(), ref.begin(), ref.end());
        p.insert(p.end(), obs.begin(), obs.end());
        casadi::DMDict arg;
        arg["x0"] = z0;
        arg["p"] = p;
        arg["lbg"] = lbg;
        arg["ubg"] = ubg;
        arg["lam_g0"] = lam;
        const auto t0 = std::chrono::steady_clock::now();
        casadi::DMDict res = solver(arg);
        solveMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        const casadi::Dict st = solver.stats();
        const bool ok = st.at("success").as_bool() || st.at("return_status").as_string() == "Maximum_Iterations_Exceeded";
        if (ok) {
            const std::vector<double> zz = res.at("x").nonzeros();
            std::copy(zz.begin(), zz.begin() + nx * (N + 1), xSol.begin());
            std::copy(zz.begin() + nx * (N + 1), zz.end(), uSol.begin());
            lam = res.at("lam_g").nonzeros();
        } else {
            std::fill(uSol.begin(), uSol.end(), 0.0);
            std::fill(lam.begin(), lam.end(), 0.0);
            for (int k = 0; k <= N; k++) std::copy(x.begin(), x.end(), xSol.begin() + nx * k);
        }
        std::copy(uSol.begin(), uSol.begin() + nu, uPrev.begin());
        return ok;
    }
};

// The K obstacles nearest to the formation (payload and the bases), as CoopScenario::updateSlots.
static void updateSlots(const CoopGeom& G, const std::vector<double>& x, const std::vector<std::vector<double>>& obs, int K,
                        std::vector<int>& slot, std::vector<double>& par)
{
    const int n = static_cast<int>(obs.size());
    std::vector<std::array<double, 2>> pts = {{x[G.poIdx()], x[G.poIdx() + 1]}};
    for (int i = 0; i < G.R; i++) pts.push_back({x[3 * i], x[3 * i + 1]});
    std::vector<int> order(n);
    std::vector<double> dist(n, 1e9);
    for (int j = 0; j < n; j++) {
        order[j] = j;
        for (const auto& q : pts) dist[j] = std::min(dist[j], std::hypot(obs[j][0] - q[0], obs[j][1] - q[1]) - obs[j][3]);
    }
    std::sort(order.begin(), order.end(), [&](int a, int b) { return dist[a] < dist[b]; });
    const int nW = std::min(n, K);
    std::vector<bool> wanted(n, false), placed(n, false);
    for (int j = 0; j < nW; j++) wanted[order[j]] = true;
    for (int l = 0; l < K; l++) {
        if (slot[l] >= 0 && wanted[slot[l]]) placed[slot[l]] = true;
        else slot[l] = -1;
    }
    for (int j = 0; j < nW; j++) {
        if (placed[order[j]]) continue;
        for (int l = 0; l < K; l++)
            if (slot[l] < 0) { slot[l] = order[j]; placed[order[j]] = true; break; }
    }
    par.assign(COOP_NOBS_PAR * K, 0.0);
    for (int l = 0; l < K; l++) {
        if (slot[l] < 0) continue;
        for (int k = 0; k < 4; k++) par[COOP_NOBS_PAR * l + k] = obs[slot[l]][k];
        par[COOP_NOBS_PAR * l + 4] = 1.0;
    }
}

int main(int argc, char** argv)
{
    std::string scenario = "stage10_eight", solverName = "n/g1_coop3_N10", tag;
    for (int a = 1; a < argc; a++) {
        const std::string arg = argv[a];
        auto next = [&]() -> std::string { if (a + 1 >= argc) { std::cerr << arg << " needs a value\n"; exit(1); } return argv[++a]; };
        if (arg == "--scenario") scenario = next();
        else if (arg == "--solver") solverName = next();
        else if (arg == "--tag") tag = next();
        else { std::cerr << "Usage: ./g1_coop3_sim --scenario NAME [--solver n/g1_coop3_N10] [--tag T]\n"; return 1; }
    }
    std::signal(SIGINT, onSigint);
    std::signal(SIGTERM, onSigint);
    const CoopNMPCParams P = defaultCoopNMPCParams();
    const CoopGeom G = makeCoopGeom(3, P);
    const int R = G.R, NH = G.NH;
    NmpcN nmpc(solverName, G, P);
    const int nx = nmpc.nx, nu = nmpc.nu;
    std::string scenPath = scenario;
    if (scenPath.size() < 5 || scenPath.substr(scenPath.size() - 5) != ".yaml")
        scenPath = std::string(SCENARIO_DIR) + "/" + scenario + ".yaml";
    CoopScenario scen(scenPath, P.po0);
    const double tilt = 45.0 * M_PI / 180.0;            // carry pose palm tilt (scenario palm_tilt_deg default)

    if (!ipc_sim_multi_g1::initSimDataIPC(false)) { std::cerr << "start unitree_mujoco_multi3 first\n"; return 1; }
    ipc_coop_nmpc::unlinkCoopIPC();
    if (!ipc_coop_nmpc::initCoopIPC(true)) return 1;
    std::printf("[coop3] %d robots, scenario %s (%.0f s), links: %s / %s\n", R, scen.name().c_str(), scen.tsim(),
                ipc_sim_multi_g1::kDefaultShmName, ipc_coop_nmpc::kDefaultShmName);

    enum Stage { WAIT, APPROACH, GRASP, RUN, DONE };
    Stage stage = WAIT;
    double stageStart = ipc_coop_nmpc::coopNow();
    std::vector<coopCommandIPC> hands(R);               // the last hand command per robot
    std::vector<uint64_t> seq(R, 0);
    auto publish = [&](int r, int phase, const double v[3]) {
        coopCommandIPC c = hands[r];
        c.phase = phase;
        for (int i = 0; i < 3; i++) c.vel[i] = v[i];
        c.stamp = ipc_coop_nmpc::coopNow();
        c.seq = ++seq[r];
        ipc_coop_nmpc::writeCommand(r, c);
    };
    const double zero[3] = {0, 0, 0};
    auto carryPose = [&](int r) {                       // g1_coop_nmpc carryPoseCommand
        for (int s = 0; s < 2; s++) {
            const int h = 2 * r + s;
            hands[r].hand_pos[3 * s + 0] = G.xibar[h][0];
            hands[r].hand_pos[3 * s + 1] = G.xibar[h][1];
            hands[r].hand_pos[3 * s + 2] = G.zbar[r] + G.xibar[h][2];
            const Eigen::Quaterniond q(palmTilt(s, tilt));
            hands[r].hand_quat[4 * s] = q.w(); hands[r].hand_quat[4 * s + 1] = q.x();
            hands[r].hand_quat[4 * s + 2] = q.y(); hands[r].hand_quat[4 * s + 3] = q.z();
        }
    };

    // grasp zeroing (averaged during GRASP): grasp point and rotation offset of each palm on the board, policy error
    std::vector<Eigen::Vector3d> rAcc(NH, Eigen::Vector3d::Zero()), bAcc(NH, Eigen::Vector3d::Zero());
    std::vector<Eigen::Vector4d> qAcc(NH, Eigen::Vector4d::Zero()), eAcc(NH, Eigen::Vector4d::Zero());
    int zeroN = 0;
    std::vector<Eigen::Vector3d> rH(NH), bias(NH);
    std::vector<Eigen::Matrix3d> palmOff(NH), biasE(NH);   // palm = R_H * palmOff ; command = target * biasE^T

    std::vector<double> x(nx, 0.0), ref, obsPar;
    std::vector<int> slot(nmpc.K, -1);
    double ref0[COOP_NREF];
    double tRun = 0.0;
    int steps = 0, solved = 0, badCmds = 0;
    std::vector<double> times;
    double uLast[3][3] = {};
    std::vector<Eigen::Vector3d> lastPalmTarget(NH);
    std::vector<Eigen::Matrix3d> lastPalmRot(NH);
    std::ofstream log;
    std::string logFile;
    double po0z = 0.0;

    const double period = 0.1;
    auto next = std::chrono::steady_clock::now();
    while (!g_stop) {
        const double now = ipc_coop_nmpc::coopNow();
        simWorldIPC w{};
        ipc_sim_multi_g1::readWorld(w);
        std::vector<coopStatusIPC> st(R);
        bool allIn = true, go = false;
        for (int r = 0; r < R; r++) {
            ipc_coop_nmpc::readStatus(r, st[r]);
            allIn = allIn && st[r].in_coop_state && now - st[r].stamp < 0.5;
            go = go || st[r].go_request;
        }
        // measured state: bases from the pelvis poses, payload = board pose, hands on the grasps (set at the zeroing)
        const Eigen::Matrix3d Rb = quatRot(w.box_quat);
        const Eigen::Vector3d pb(w.box_pos[0], w.box_pos[1], w.box_pos[2]);
        for (int i = 0; i < R; i++) {
            x[3 * i] = w.pelvis_pos[i][0];
            x[3 * i + 1] = w.pelvis_pos[i][1];
            x[3 * i + 2] = yawOf(quatRot(w.pelvis_quat[i]));
        }
        for (int k = 0; k < 3; k++) x[G.poIdx() + k] = pb[k];
        putRot(Rb, &x[G.poIdx() + 3]);

        if (stage == WAIT) {
            for (int r = 0; r < R; r++) publish(r, COOP_PHASE_WAIT, zero);
            if (allIn) { stage = APPROACH; stageStart = now; std::printf("[coop3] all robots in CoopNMPC: carry pose\n"); }
        } else if (stage == APPROACH) {
            for (int r = 0; r < R; r++) { carryPose(r); publish(r, COOP_PHASE_APPROACH, zero); }
            if (!allIn) { stage = WAIT; std::printf("[coop3] a robot left CoopNMPC\n"); }
            else if (go && now - stageStart > 3.0) {
                simRequestIPC req{};
                ipc_sim_multi_g1::readRequest(req);
                req.grasp_request = 1;
                ipc_sim_multi_g1::writeRequest(req);
                std::printf("[coop3] start: stand released, tape stuck, the board settles\n");
                stage = GRASP; stageStart = now;
            }
        } else if (stage == GRASP) {
            for (int r = 0; r < R; r++) publish(r, COOP_PHASE_APPROACH, zero);   // hold the last approach targets
            const double settled = now - stageStart;
            if (settled > 1.0 && settled <= 1.5) {     // average the last 0.5 s
                bool ok = true;
                for (int r = 0; r < R; r++) ok = ok && st[r].palm_valid;
                if (ok) {
                    for (int r = 0; r < R; r++) {
                        const Eigen::Matrix3d RB = rotZ(x[3 * r + 2]);
                        for (int s = 0; s < 2; s++) {
                            const int h = 2 * r + s;
                            const Eigen::Vector3d pp(w.palm_pos[h][0], w.palm_pos[h][1], w.palm_pos[h][2]);
                            const Eigen::Matrix3d Rp = quatRot(w.palm_quat[h]);
                            rAcc[h] += Rb.transpose() * (pp - pb);
                            // palm rotation relative to the NMPC hand frame R_H = R_board Rz(Qyaw)
                            const Eigen::Quaterniond qo(( Rb * rotZ(G.Qyaw[h])).transpose() * Rp);
                            Eigen::Vector4d v(qo.w(), qo.x(), qo.y(), qo.z());
                            if (qAcc[h].dot(v) < 0) v = -v;
                            qAcc[h] += v;
                            // policy error: forward-kinematics palm - commanded palm (heading frame), and its rotation
                            const double* fp = st[r].palm_pos + 3 * s;
                            const double* cp = hands[r].hand_pos + 3 * s;
                            bAcc[h] += Eigen::Vector3d(fp[0] - cp[0], fp[1] - cp[1], fp[2] - cp[2]);
                            const Eigen::Matrix3d Rc = quatRot(hands[r].hand_quat + 4 * s), Rf = quatRot(st[r].palm_quat + 4 * s);
                            const Eigen::Quaterniond qe(Rc.transpose() * Rf);
                            Eigen::Vector4d ve(qe.w(), qe.x(), qe.y(), qe.z());
                            if (eAcc[h].dot(ve) < 0) ve = -ve;
                            eAcc[h] += ve;
                            (void)RB;
                        }
                    }
                    zeroN++;
                }
            } else if (settled > 1.5) {
                if (zeroN == 0) { std::printf("[coop3] no palm measurement to zero the grasp: stopping\n"); stage = DONE; continue; }
                double worst = 0.0;
                for (int h = 0; h < NH; h++) {
                    rH[h] = rAcc[h] / zeroN;
                    bias[h] = bAcc[h] / zeroN;
                    const Eigen::Vector4d q = qAcc[h].normalized(), e = eAcc[h].normalized();
                    palmOff[h] = Eigen::Quaterniond(q[0], q[1], q[2], q[3]).toRotationMatrix();
                    biasE[h] = Eigen::Quaterniond(e[0], e[1], e[2], e[3]).toRotationMatrix();
                    worst = std::max(worst, (rH[h] - Eigen::Vector3d(G.r[h][0], G.r[h][1], 0.0)).norm());
                    std::printf("[coop3]   hand %d: grasp (%+.3f %+.3f %+.3f) board frame, policy error (%+.1f %+.1f %+.1f) cm\n", h,
                                rH[h].x(), rH[h].y(), rH[h].z(), 100 * bias[h].x(), 100 * bias[h].y(), 100 * bias[h].z());
                }
                std::printf("[coop3] grasp zeroed over %d samples (largest offset from the nominal grasp %.1f cm)\n", zeroN, 100 * worst);
                // the scenario starts where the board is (scenario frame = the board's start pose)
                scen.setStart(pb.x(), pb.y(), pb.z(), yawOf(Rb));
                po0z = pb.z();
                std::filesystem::create_directories(std::filesystem::path(LOG_DIR) / "coop_nmpc");
                std::time_t tt = std::time(nullptr);
                std::tm lt{};
                localtime_r(&tt, &lt);
                std::ostringstream nm;
                nm << "sim3_" << scen.name() << (tag.empty() ? "" : "_" + tag) << "_" << std::put_time(&lt, "%Y-%m-%d_%H-%M-%S") << ".csv";
                logFile = (std::filesystem::path(LOG_DIR) / "coop_nmpc" / nm.str()).string();
                log.open(logFile);
                log << "t,ok,solve_ms,po_x,po_y,po_z,ref_x,ref_y,ref_z,err_pos,box_tilt_deg,yaw,ref_yaw";
                for (int i = 0; i < R; i++) log << ",b" << i << "_x,b" << i << "_y,b" << i << "_yaw,v" << i << "_x,v" << i << "_y,w" << i;
                for (int h = 0; h < NH; h++) log << ",tape" << h;
                log << ",other_fn,held\n";
                log << std::setprecision(6);
                for (int r = 0; r < R; r++) for (int i = 0; i < 3; i++) uLast[r][i] = 0.0;
                for (int h = 0; h < NH; h++) {
                    lastPalmTarget[h] = Eigen::Vector3d(w.palm_pos[h][0], w.palm_pos[h][1], w.palm_pos[h][2]);
                    lastPalmRot[h] = quatRot(w.palm_quat[h]);
                }
                stage = RUN; stageStart = now; tRun = 0.0;
                std::printf("[coop3] RUN\n");
            }
        } else if (stage == RUN) {
            if (!allIn) { std::printf("[coop3] a robot left CoopNMPC: stopping\n"); stage = DONE; continue; }
            // hands on the measured grasps
            for (int h = 0; h < NH; h++) {
                const int o = 3 * R + 12 * h;
                const Eigen::Vector3d ph = pb + Rb * rH[h];
                for (int i = 0; i < 3; i++) x[o + i] = ph[i];
                putRot(Rb * rotZ(G.Qyaw[h]), &x[o + 3]);
            }
            // grasp monitor: a palm far from its grasp (the board slipped or tore off) -> stop
            double gWorst = 0.0;
            for (int h = 0; h < NH; h++)
                gWorst = std::max(gWorst, (Eigen::Vector3d(w.palm_pos[h][0], w.palm_pos[h][1], w.palm_pos[h][2]) - (pb + Rb * rH[h])).norm());
            scen.referenceHorizon(tRun, P.Ts, nmpc.N, ref);
            scen.reference(tRun, ref0);
            updateSlots(G, x, scen.obstacles(), nmpc.K, slot, obsPar);
            const bool ok = nmpc.solve(x, ref, obsPar);
            steps++;
            solved += ok;
            times.push_back(nmpc.solveMs);
            std::vector<double> x1(nx);
            std::copy(nmpc.xSol.begin() + nx, nmpc.xSol.begin() + 2 * nx, x1.begin());
            // palm targets: the predicted next node, in each robot's heading frame (predicted pelvis), minus the policy error
            std::vector<coopCommandIPC> cand = hands;
            std::string why = ok ? "" : "NLP failed";
            for (int r = 0; r < R && why.empty(); r++) {
                const Eigen::Matrix3d RB = rotZ(x1[3 * r + 2]);
                const Eigen::Vector3d pB(x1[3 * r], x1[3 * r + 1], 0.0);
                for (int s = 0; s < 2; s++) {
                    const int h = 2 * r + s;
                    const int o = 3 * R + 12 * h;
                    const Eigen::Vector3d pt(x1[o], x1[o + 1], x1[o + 2]);
                    const Eigen::Matrix3d Rt = rotOf(&x1[o + 3]) * palmOff[h];
                    Eigen::Vector3d xi = RB.transpose() * (pt - pB) - bias[h];
                    const Eigen::Matrix3d Rc = RB.transpose() * Rt * biasE[h].transpose();
                    // command monitor (palm part): step and box, as g1_coop_nmpc's defaults
                    if ((pt - lastPalmTarget[h]).norm() > 0.08) why = "palm step > 8 cm";
                    const double xs = xi.x(), ys = (s == 0 ? xi.y() : -xi.y()), zs = xi.z();
                    if (xs < 0.10 || xs > 0.55 || ys < 0.03 || ys > 0.40 || zs < 0.65 || zs > 1.10) why = "palm outside the workspace box";
                    for (int i = 0; i < 3; i++) cand[r].hand_pos[3 * s + i] = xi[i];
                    const Eigen::Quaterniond q(Rc);
                    cand[r].hand_quat[4 * s] = q.w(); cand[r].hand_quat[4 * s + 1] = q.x();
                    cand[r].hand_quat[4 * s + 2] = q.y(); cand[r].hand_quat[4 * s + 3] = q.z();
                }
                for (int i = 0; i < 3; i++)
                    if (std::fabs(nmpc.uSol[15 * r + i] - uLast[r][i]) > (i < 2 ? 0.5 : 0.6)) why = "walking command step";
            }
            const bool held = !why.empty();
            if (!held) {
                badCmds = 0;
                for (int r = 0; r < R; r++) {
                    hands[r] = cand[r];
                    const double v[3] = {nmpc.uSol[15 * r], nmpc.uSol[15 * r + 1], nmpc.uSol[15 * r + 2]};
                    publish(r, COOP_PHASE_RUN, v);
                    for (int i = 0; i < 3; i++) uLast[r][i] = v[i];
                }
                for (int h = 0; h < NH; h++) {
                    const int o = 3 * R + 12 * h;
                    lastPalmTarget[h] = Eigen::Vector3d(x1[o], x1[o + 1], x1[o + 2]);
                }
            } else {
                badCmds++;
                for (int r = 0; r < R; r++) { publish(r, COOP_PHASE_RUN, zero); for (int i = 0; i < 3; i++) uLast[r][i] = 0.0; }
                std::printf("[coop3] t = %.1f s: COMMAND NOT SENT (%s): robots hold (%d/3)\n", tRun, why.c_str(), badCmds);
            }
            // log
            const double e = std::sqrt(std::pow(pb.x() - ref0[0], 2) + std::pow(pb.y() - ref0[1], 2) + std::pow(pb.z() - ref0[2], 2));
            const double boxTilt = std::acos(std::max(-1.0, std::min(1.0, Rb(2, 2)))) * 180 / M_PI;
            log << tRun << "," << (held ? 3 : ok ? 1 : 0) << "," << nmpc.solveMs << "," << pb.x() << "," << pb.y() << "," << pb.z()
                << "," << ref0[0] << "," << ref0[1] << "," << ref0[2] << "," << e << "," << boxTilt << "," << yawOf(Rb) << ","
                << yawOf(rotOf(ref0 + 3));
            for (int i = 0; i < R; i++)
                log << "," << x[3 * i] << "," << x[3 * i + 1] << "," << x[3 * i + 2] << "," << nmpc.uSol[15 * i] << ","
                    << nmpc.uSol[15 * i + 1] << "," << nmpc.uSol[15 * i + 2];
            for (int h = 0; h < NH; h++) log << "," << w.tape_force[h];
            log << "," << w.other_fn << "," << held << "\n";
            if (steps % 20 == 0)
                std::printf("t = %5.1f s | solve %4.0f ms | board (%.2f, %.2f, %.3f) ref (%.2f, %.2f) err %.3f m | tilt %.1f deg\n",
                            tRun, nmpc.solveMs, pb.x(), pb.y(), pb.z(), ref0[0], ref0[1], e, boxTilt);
            if (badCmds >= 3) { std::printf("[coop3] 3 bad commands in a row: NMPC stopped, robots stand and hold\n"); stage = DONE; }
            if (gWorst > 0.08) { std::printf("[coop3] t = %.1f s: GRASP LOST (a palm %.1f cm from its grasp): stopping\n", tRun, 100 * gWorst); stage = DONE; }
            if (std::fabs(pb.z() - po0z) > 0.25) { std::printf("[coop3] the board fell: stopping\n"); stage = DONE; }
            tRun += P.Ts;
            if (tRun >= scen.tsim() - 1e-9) stage = DONE;
        } else {   // DONE
            for (int r = 0; r < R; r++) publish(r, COOP_PHASE_DONE, zero);
            if (steps > 0) {
                std::vector<double> s = times;
                std::sort(s.begin(), s.end());
                double ref1[COOP_NREF];
                scen.reference(1e9, ref1);
                std::printf("\nSolved %d/%d NLPs | median %.0f ms, max %.0f ms\n", solved, steps, s[s.size() / 2], s.back());
                std::printf("final payload (%.3f, %.3f, %.3f), goal (%.2f, %.2f, %.2f)\nLog: %s\n", pb.x(), pb.y(), pb.z(), ref1[0],
                            ref1[1], ref1[2], logFile.c_str());
                log.close();
                steps = 0;
            }
        }
        next += std::chrono::milliseconds(static_cast<int>(period * 1000));
        const auto tNow = std::chrono::steady_clock::now();
        if (next < tNow) next = tNow;
        std::this_thread::sleep_until(next);
    }
    for (int r = 0; r < R; r++) publish(r, COOP_PHASE_DONE, zero);
    if (log.is_open()) log.close();
    std::cout << "[coop3] stopped" << std::endl;
    usleep(200000);
    ipc_coop_nmpc::closeCoopIPC();
    ipc_coop_nmpc::unlinkCoopIPC();
    ipc_sim_multi_g1::closeSimDataIPC();
    return 0;
}
