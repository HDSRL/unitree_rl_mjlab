// coop_ablation: the --ideal loop of g1_coop_nmpc (no robots, no simulator) for the RA-L ablations
// (branch ablations_ral). One run = one scenario with one solver variant; it appends one summary row to
// a results CSV and writes a per-step log like the coordinator's (plus metric columns).
//
//   ./coop_ablation --solver NAME --scenario S --tag T --out results.csv
//        [--iters n --tol t]          IPOPT budget (default: the deployed 4 iterations)
//        [--qp-iters n]               re-linearize the QP up to n times (1 = plain CBF-QP; e.g. 5 = exact one step)
//        [--qp NAME_qp]               baseline: the solver's first input filtered by the one-step CBF-QP
//                                     NAME_qp.so (written by g1_coop_nmpc_formulation --qp-filter)
//        [--delay d]                  every robot gets each command d NMPC steps late
//        [--delay-max D --loss p]     each robot's link: each command late by a uniform 0..D steps, or lost
//                                     with probability p; the robot keeps the newest command it has (hold last)
//        [--seed s]
//
// Plant. Without delays: the --ideal plant of the coordinator (x+ = Fd(x, u), hands put back on the grasp).
// With --delay / --delay-max (each robot moves with ITS command, the commands of the two robots no longer
// agree): bases and hands move with the command each robot has; the box is the rigid fit (Kabsch) to the
// four palms; then the hands are put back on the grasp. "strain" = the largest palm distance from that fit
// before they are put back: how much the robots pull the box apart (on hardware: tape and arm forces).
//
// Safety metrics, from the geometry, with ALL obstacles of the scenario (not only the solver's slots), no
// margins (the barriers add delta margins on top):
//   clr_box   box (its real size, centre CARRY_BOX_DZ above the palm plane) to obstacle surface
//   clr_hand  palm sphere (rhoH) to obstacle surface
//   clr_base  robot footprint circle (rhoB) to obstacle (top view)
//   clr_bb    footprint to footprint
//   clr_torso palm sphere to torso sphere
//   ws_max    largest e' Pws e of the hand workspace ellipsoids (> 1: outside)
//   palm_deg  largest palm rotation from the carry pose relative to its pelvis
// Negative clearance = contact.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <casadi/casadi.hpp>

#include "CoopLog.hpp"
#include "CoopNMPC.hpp"
#include "CoopScenario.hpp"

static Eigen::Matrix3d stateRot(const double* v)
{
    Eigen::Matrix3d R;
    for (int c = 0; c < 3; c++)
        for (int r = 0; r < 3; r++) R(r, c) = v[3 * c + r];
    return R;
}
static void writeRot(const Eigen::Matrix3d& R, double* v)
{
    for (int c = 0; c < 3; c++)
        for (int r = 0; r < 3; r++) v[3 * c + r] = R(r, c);
}
static Eigen::Matrix3d rotZ(double a)
{
    return Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}
static Eigen::Matrix3d expSO3(const Eigen::Vector3d& w)
{
    const double th = w.norm();
    if (th < 1e-12) return Eigen::Matrix3d::Identity();
    return Eigen::AngleAxisd(th, w / th).toRotationMatrix();
}
static double rotAngleDeg(const Eigen::Matrix3d& R)
{
    const double c = std::max(-1.0, std::min(1.0, 0.5 * (R.trace() - 1.0)));
    return std::acos(c) * 180.0 / M_PI;
}

struct Metrics
{
    double clrBox = 1e9, clrHand = 1e9, clrBase = 1e9, clrBB = 1e9, clrTorso = 1e9;
    double wsMax = 0.0, palmDeg = 0.0;
};

static Metrics evalMetrics(const CoopNMPCParams& P, const double* x, const std::vector<std::vector<double>>& obs)
{
    Metrics M;
    const Eigen::Vector3d po(x[54], x[55], x[56]);
    const Eigen::Matrix3d Ro = stateRot(x + 57);
    const Eigen::Vector3d c = po + Ro * Eigen::Vector3d(0, 0, CARRY_BOX_DZ);
    const Eigen::Vector3d half(P.box[0], P.box[1], P.box[2]);
    Eigen::Vector3d pB[2];
    Eigen::Matrix3d RB[2];
    for (int i = 0; i < 2; i++) {
        pB[i] = Eigen::Vector3d(x[3 * i], x[3 * i + 1], P.zbar[i]);
        RB[i] = rotZ(x[3 * i + 2]);
    }
    for (const auto& o : obs) {
        const Eigen::Vector3d op(o[0], o[1], o[2]);
        const double r = o[3];
        // box: closest point of the oriented box to the obstacle centre
        const Eigen::Vector3d q = Ro.transpose() * (op - c);
        const Eigen::Vector3d qc = q.cwiseMax(-half).cwiseMin(half);
        M.clrBox = std::min(M.clrBox, (q - qc).norm() - r);
        for (int h = 0; h < 4; h++) {
            const Eigen::Vector3d ph(x[6 + 12 * h], x[7 + 12 * h], x[8 + 12 * h]);
            M.clrHand = std::min(M.clrHand, (ph - op).norm() - r - P.rhoH);
        }
        for (int i = 0; i < 2; i++)
            M.clrBase = std::min(M.clrBase, std::hypot(pB[i][0] - op[0], pB[i][1] - op[1]) - r - P.rhoB);
    }
    M.clrBB = std::hypot(pB[0][0] - pB[1][0], pB[0][1] - pB[1][1]) - 2 * P.rhoB;
    for (int h = 0; h < 4; h++) {
        const int i = P.rob[h];
        const Eigen::Vector3d ph(x[6 + 12 * h], x[7 + 12 * h], x[8 + 12 * h]);
        const Eigen::Vector3d torso = pB[i] + RB[i] * Eigen::Vector3d(P.torsoOff[0], P.torsoOff[1], P.torsoOff[2]);
        M.clrTorso = std::min(M.clrTorso, (ph - torso).norm() - P.rhoH - P.rhoT);
        const Eigen::Vector3d e = RB[i].transpose() * (ph - pB[i]) - Eigen::Vector3d(P.xibar[h][0], P.xibar[h][1], P.xibar[h][2]);
        double v = 0.0;
        for (int k = 0; k < 3; k++) v += e[k] * e[k] / (P.wsAxes[k] * P.wsAxes[k]);
        M.wsMax = std::max(M.wsMax, v);
        M.palmDeg = std::max(M.palmDeg, rotAngleDeg(RB[i].transpose() * stateRot(x + 6 + 12 * h + 3)));
    }
    return M;
}

// Box pose fitted to the four palm points (Kabsch), given the grasp points r_h in the payload frame.
static void fitBox(const CoopNMPCParams& P, const double* x, Eigen::Vector3d& po, Eigen::Matrix3d& Ro, double& strain)
{
    Eigen::Vector3d rc = Eigen::Vector3d::Zero(), pc = Eigen::Vector3d::Zero();
    Eigen::Vector3d rr[4], pp[4];
    for (int h = 0; h < 4; h++) {
        rr[h] = Eigen::Vector3d(P.r[h][0], P.r[h][1], P.r[h][2]);
        pp[h] = Eigen::Vector3d(x[6 + 12 * h], x[7 + 12 * h], x[8 + 12 * h]);
        rc += rr[h] / 4.0;
        pc += pp[h] / 4.0;
    }
    Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
    for (int h = 0; h < 4; h++) C += (pp[h] - pc) * (rr[h] - rc).transpose();
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(C, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
    D(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant();
    Ro = svd.matrixU() * D * svd.matrixV().transpose();
    po = pc - Ro * rc;
    strain = 0.0;
    for (int h = 0; h < 4; h++) strain = std::max(strain, (pp[h] - (po + Ro * rr[h])).norm());
}

// One command message to robot i: its 15 inputs (base 3, left hand 6, right hand 6), sent at step k.
struct Msg { int sent; int arrive; double u[15]; };

int main(int argc, char** argv)
{
    std::string solverName = "g1_coop_nmpc", scenario = "advisor", tag = "run", out = "ablation_results.csv", qpName;
    int iters = -1, delay = 0, delayMax = -1, seed = 1, qpIters = 1;
    double tol = -1.0, loss = 0.0;
    for (int a = 1; a < argc; a++) {
        const std::string arg = argv[a];
        auto next = [&]() -> std::string {
            if (a + 1 >= argc) { std::cerr << arg << " needs a value" << std::endl; exit(1); }
            return argv[++a];
        };
        if (arg == "--solver") solverName = next();
        else if (arg == "--scenario") scenario = next();
        else if (arg == "--tag") tag = next();
        else if (arg == "--out") out = next();
        else if (arg == "--iters") iters = std::stoi(next());
        else if (arg == "--tol") tol = std::stod(next());
        else if (arg == "--qp") qpName = next();
        else if (arg == "--qp-iters") qpIters = std::stoi(next());
        else if (arg == "--delay") delay = std::stoi(next());
        else if (arg == "--delay-max") delayMax = std::stoi(next());
        else if (arg == "--loss") loss = std::stod(next());
        else if (arg == "--seed") seed = std::stoi(next());
        else { std::cerr << "unknown option " << arg << std::endl; return 1; }
    }
    const bool linkModel = delay > 0 || delayMax >= 0 || loss > 0.0;
    std::string scenPath = scenario;
    if (scenPath.size() < 5 || scenPath.substr(scenPath.size() - 5) != ".yaml")
        scenPath = std::string(SCENARIO_DIR) + "/" + scenario + ".yaml";

    CoopNMPC nmpc(solverName + "_nlp.so", solverName + "_funcs.so", "ma57", iters, tol);
    CoopScenario scen(scenPath, nmpc.params().po0);
    const CoopNMPCParams& P = nmpc.params();
    const int K = nmpc.numSlots();
    const int nh = nmpc.numBarriers();
    const int nsim = static_cast<int>(std::lround(scen.tsim() / P.Ts));

    // Baseline CBF-QP filter: min |du|^2 s.t. lbg - g <= A du <= ubg - g (qpOASES, dense).
    casadi::Function qpData, qpSolver;
    std::vector<double> qlb, qub;
    int nq = 0;
    if (!qpName.empty()) {
        qpData = casadi::external("qp_data", qpName + ".so");
        casadi::Function qb = casadi::external("qp_bounds", qpName + ".so");
        std::vector<casadi::DM> b = qb(std::vector<casadi::DM>{});
        qlb = b[0].nonzeros();
        qub = b[1].nonzeros();
        nq = static_cast<int>(qlb.size());
        casadi::SpDict qp = {{"h", casadi::Sparsity::dense(COOP_NU, COOP_NU)},
                             {"a", casadi::Sparsity::dense(nq, COOP_NU)}};
        casadi::Dict o;
        o["printLevel"] = "none";
        o["error_on_fail"] = false;
        qpSolver = casadi::conic("cbfqp", "qpoases", qp, o);
        std::cout << "CBF-QP filter: " << nq << " constraints" << std::endl;
    }

    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    std::deque<Msg> queue[2];
    double held[2][15];
    for (int i = 0; i < 2; i++) for (int j = 0; j < 15; j++) held[i][j] = 0.0;
    int heldSent[2] = {-1, -1};

    double x[COOP_NX];
    nmpc.initialState(x);
    nmpc.reset();
    scen.resetSlots();

    // logs
    const std::filesystem::path dir = std::filesystem::path(LOG_DIR) / "coop_ablation";
    std::filesystem::create_directories(dir);
    const std::string logFile = (dir / (tag + "_" + scen.name() + ".csv")).string();
    CoopLog log;
    log.open(logFile, nh, {"qp_ms", "qp_ok", "clr_box", "clr_hand", "clr_base", "clr_bb", "clr_torso", "ws_max",
                           "palm_deg", "err_pos", "err_rot_deg", "strain"});

    std::vector<double> obs, ref, h(nh), times, qpTimes;
    double ref0[COOP_NREF];
    int solved = 0, qpFails = 0;
    double maxQpViol = 0.0;   // largest true violation of the one-step CBF rows at the applied (filtered) input
    Metrics worst;
    double sumPos2 = 0.0, sumRot2 = 0.0, maxPos = 0.0, maxStrain = 0.0, sumStrain2 = 0.0;
    int nBoxViol = 0, nHandViol = 0, nBaseViol = 0, nBBViol = 0, nTorsoViol = 0, nWsViol = 0, nPalmViol = 0;
    const auto& allObs = scen.obstacles();

    for (int k = 0; k < nsim; k++) {
        const double t = k * P.Ts;
        scen.referenceHorizon(t, P.Ts, P.N, ref);
        scen.updateSlots(x, obs, K);
        const bool ok = nmpc.solve(x, ref, obs);
        if (ok) solved++;
        times.push_back(nmpc.lastSolveMs());
        double u0[COOP_NU];
        nmpc.firstInput(u0);

        // baseline: filter u0 through the one-step CBF-QP. Iteration i linearizes the constraints at the current
        // filtered input ui and solves min |ui + d - un|^2 s.t. lbg <= g(ui) + A(ui) d <= ubg. One iteration = the
        // usual CBF-QP (linearized at the nominal input); --qp-iters > 1 = an SQP that enforces the one-step CBF
        // condition of the nonlinear discrete model exactly (stops when the true rows hold to 1e-6).
        double qpMs = 0.0;
        int qpOk = -1;
        if (!qpName.empty()) {
            const std::vector<double> obsAll = obs;   // the filter sees the same slots as the NMPC
            const std::vector<double> un(u0, u0 + COOP_NU);
            std::vector<double> ui = un;
            bool qok = true;
            const auto t0 = std::chrono::steady_clock::now();
            for (int it = 0; it < qpIters && qok; it++) {
                std::vector<casadi::DM> d = qpData(std::vector<casadi::DM>{
                    casadi::DM(std::vector<double>(x, x + COOP_NX)), casadi::DM(ui), casadi::DM(obsAll)});
                const std::vector<double> g = d[1].nonzeros();
                double worst = 0.0;
                std::vector<double> lba(nq), uba(nq);
                for (int j = 0; j < nq; j++) {
                    worst = std::max(worst, std::max(qlb[j] - g[j], g[j] - qub[j]));
                    lba[j] = std::isinf(qlb[j]) ? qlb[j] : qlb[j] - g[j];
                    uba[j] = std::isinf(qub[j]) ? qub[j] : qub[j] - g[j];
                }
                if (it > 0 && worst < 1e-6) break;   // the true one-step conditions hold
                std::vector<double> lin(COOP_NU);
                for (int j = 0; j < COOP_NU; j++) lin[j] = ui[j] - un[j];   // gradient of |ui + d - un|^2 / 2 at d = 0
                casadi::DMDict arg;
                arg["h"] = casadi::DM::eye(COOP_NU);
                arg["g"] = lin;
                arg["a"] = d[0];
                arg["lba"] = lba;
                arg["uba"] = uba;
                casadi::DMDict res = qpSolver(arg);
                qok = qpSolver.stats().at("success").as_bool();
                if (qok) {
                    const std::vector<double> dd = res.at("x").nonzeros();
                    for (int j = 0; j < COOP_NU; j++) ui[j] += dd[j];
                }
            }
            qpMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            qpTimes.push_back(qpMs);
            // true one-step violation at the input that is applied
            if (qok) {
                std::vector<casadi::DM> d = qpData(std::vector<casadi::DM>{
                    casadi::DM(std::vector<double>(x, x + COOP_NX)), casadi::DM(ui), casadi::DM(obsAll)});
                const std::vector<double> g = d[1].nonzeros();
                double worst = 0.0;
                for (int j = 0; j < nq; j++) worst = std::max(worst, std::max(qlb[j] - g[j], g[j] - qub[j]));
                maxQpViol = std::max(maxQpViol, worst);
            }
            qpOk = qok ? 1 : 0;
            if (qok) {
                for (int j = 0; j < COOP_NU; j++) u0[j] = ui[j];
            } else {
                qpFails++;
                for (int j = 0; j < COOP_NU; j++) u0[j] = 0.0;   // as a failed NMPC solve: stop
            }
        }

        double xp[COOP_NX];
        double strain = 0.0;
        if (!linkModel) {
            nmpc.model(x, u0, xp);
        } else {
            // each robot's link: send u0's part, receive what has arrived, keep the newest
            for (int i = 0; i < 2; i++) {
                Msg m;
                m.sent = k;
                int d = delay;
                if (delayMax >= 0) d = static_cast<int>(std::floor(uni(rng) * (delayMax + 1)));
                m.arrive = k + d;
                for (int j = 0; j < 15; j++) m.u[j] = u0[15 * i + j];
                if (uni(rng) >= loss) queue[i].push_back(m);
                for (auto it = queue[i].begin(); it != queue[i].end();) {
                    if (it->arrive <= k) {
                        if (it->sent > heldSent[i]) {
                            heldSent[i] = it->sent;
                            for (int j = 0; j < 15; j++) held[i][j] = it->u[j];
                        }
                        it = queue[i].erase(it);
                    } else {
                        ++it;
                    }
                }
            }
            // move bases and hands with what each robot has
            for (int i = 0; i < COOP_NX; i++) xp[i] = x[i];
            for (int i = 0; i < 2; i++) {
                const double psi = x[3 * i + 2];
                xp[3 * i] += P.Ts * (std::cos(psi) * held[i][0] - std::sin(psi) * held[i][1]);
                xp[3 * i + 1] += P.Ts * (std::sin(psi) * held[i][0] + std::cos(psi) * held[i][1]);
                xp[3 * i + 2] += P.Ts * held[i][2];
            }
            for (int hh = 0; hh < 4; hh++) {
                const int i = P.rob[hh], s = P.side[hh];
                const double* uh = held[i] + 3 + 6 * s;
                double* p = xp + 6 + 12 * hh;
                for (int j = 0; j < 3; j++) p[j] += P.Ts * uh[j];
                const Eigen::Matrix3d Rn = expSO3(P.Ts * Eigen::Vector3d(uh[3], uh[4], uh[5])) * stateRot(x + 6 + 12 * hh + 3);
                writeRot(Rn, p + 3);
            }
            Eigen::Vector3d po;
            Eigen::Matrix3d Ro;
            fitBox(P, xp, po, Ro, strain);
            for (int j = 0; j < 3; j++) xp[54 + j] = po[j];
            writeRot(Ro, xp + 57);
        }

        // metrics of the state the solve started from
        scen.reference(t, ref0);
        const Metrics M = evalMetrics(P, x, allObs);
        const Eigen::Vector3d ep(x[54] - ref0[0], x[55] - ref0[1], x[56] - ref0[2]);
        const double eRot = rotAngleDeg(stateRot(ref0 + 3).transpose() * stateRot(x + 57));
        if (k > 0) {   // k = 0: the start, before any control
            sumPos2 += ep.squaredNorm();
            sumRot2 += eRot * eRot;
            maxPos = std::max(maxPos, ep.norm());
        }
        maxStrain = std::max(maxStrain, strain);
        sumStrain2 += strain * strain;
        worst.clrBox = std::min(worst.clrBox, M.clrBox);
        worst.clrHand = std::min(worst.clrHand, M.clrHand);
        worst.clrBase = std::min(worst.clrBase, M.clrBase);
        worst.clrBB = std::min(worst.clrBB, M.clrBB);
        worst.clrTorso = std::min(worst.clrTorso, M.clrTorso);
        worst.wsMax = std::max(worst.wsMax, M.wsMax);
        worst.palmDeg = std::max(worst.palmDeg, M.palmDeg);
        nBoxViol += M.clrBox < 0; nHandViol += M.clrHand < 0; nBaseViol += M.clrBase < 0; nBBViol += M.clrBB < 0;
        nTorsoViol += M.clrTorso < 0; nWsViol += M.wsMax > 1.0; nPalmViol += M.palmDeg > P.palmMaxDeg + 1e-6 && P.palmMaxDeg > 0;

        nmpc.barriers(x, obs, h.data());
        const double extra[12] = {qpMs, static_cast<double>(qpOk), M.clrBox, M.clrHand, M.clrBase, M.clrBB, M.clrTorso,
                                  M.wsMax, M.palmDeg, ep.norm(), eRot, strain};
        log.write(t, ok ? 1 : 0, nmpc.lastSolveMs(), nmpc.lastIterations(), x, u0, h.data(), 0.0, ref0, extra);

        for (int i = 0; i < COOP_NX; i++) x[i] = xp[i];
        nmpc.projectToGrasp(x);
    }
    scen.reference(nsim * P.Ts, ref0);
    {
        const Metrics M = evalMetrics(P, x, allObs);
        const Eigen::Vector3d ep(x[54] - ref0[0], x[55] - ref0[1], x[56] - ref0[2]);
        const double extra[12] = {0, -1, M.clrBox, M.clrHand, M.clrBase, M.clrBB, M.clrTorso, M.wsMax, M.palmDeg,
                                  ep.norm(), rotAngleDeg(stateRot(ref0 + 3).transpose() * stateRot(x + 57)), 0};
        nmpc.barriers(x, obs, h.data());
        log.write(nsim * P.Ts, -1, 0.0, 0, x, nullptr, h.data(), 0.0, ref0, extra);
    }
    log.close();

    auto pct = [](std::vector<double> v, double q) {
        if (v.empty()) return 0.0;
        std::sort(v.begin(), v.end());
        return v[std::min(v.size() - 1, static_cast<size_t>(q * (v.size() - 1) + 0.5))];
    };
    double mean = 0.0;
    for (double v : times) mean += v;
    mean /= std::max<size_t>(1, times.size());
    const double finalErr = std::sqrt(std::pow(x[54] - ref0[0], 2) + std::pow(x[55] - ref0[1], 2) + std::pow(x[56] - ref0[2], 2));
    const double finalRot = rotAngleDeg(stateRot(ref0 + 3).transpose() * stateRot(x + 57));
    const int nCtl = std::max(1, nsim - 1);

    const bool newFile = !std::filesystem::exists(out);
    std::ofstream f(out, std::ios::app);
    if (newFile) {
        f << "tag,scenario,solver,N,slots,barriers,variables,constraints,iters_opt,qp,delay,delay_max,loss,steps,solved,"
             "qp_fails,solve_med_ms,solve_mean_ms,solve_p95_ms,solve_max_ms,qp_med_ms,qp_max_ms,"
             "track_pos_rms_m,track_pos_max_m,track_rot_rms_deg,final_err_m,final_rot_deg,strain_rms_m,strain_max_m,"
             "clr_box_min,clr_hand_min,clr_base_min,clr_bb_min,clr_torso_min,ws_max,palm_max_deg,"
             "viol_box,viol_hand,viol_base,viol_bb,viol_torso,viol_ws,viol_palm,qp_iters,qp_true_viol,log\n";
    }
    f << std::setprecision(6);
    f << tag << "," << scen.name() << "," << solverName << "," << P.N << "," << K << "," << nh << ","
      << nmpc.numVariables() << "," << nmpc.numConstraints() << "," << (iters > 0 ? iters : P.ipoptMaxIter) << ","
      << (qpName.empty() ? 0 : 1) << "," << delay << "," << delayMax << "," << loss << "," << nsim << "," << solved << ","
      << qpFails << "," << pct(times, 0.5) << "," << mean << "," << pct(times, 0.95) << "," << pct(times, 1.0) << ","
      << pct(qpTimes, 0.5) << "," << pct(qpTimes, 1.0) << ","
      << std::sqrt(sumPos2 / nCtl) << "," << maxPos << "," << std::sqrt(sumRot2 / nCtl) << "," << finalErr << ","
      << finalRot << "," << std::sqrt(sumStrain2 / nsim) << "," << maxStrain << ","
      << worst.clrBox << "," << worst.clrHand << "," << worst.clrBase << "," << worst.clrBB << "," << worst.clrTorso << ","
      << worst.wsMax << "," << worst.palmDeg << ","
      << nBoxViol << "," << nHandViol << "," << nBaseViol << "," << nBBViol << "," << nTorsoViol << "," << nWsViol << ","
      << nPalmViol << "," << qpIters << "," << maxQpViol << "," << logFile << "\n";

    std::printf("[%s] %s | %d/%d solved | solve med %.1f p95 %.1f max %.1f ms | track rms %.3f m, final %.3f m | "
                "clr box %.3f hand %.3f base %.3f | ws %.2f palm %.1f | qp fails %d | strain max %.3f\n",
                tag.c_str(), scen.name().c_str(), solved, nsim, pct(times, 0.5), pct(times, 0.95), pct(times, 1.0),
                std::sqrt(sumPos2 / nCtl), finalErr, worst.clrBox, worst.clrHand, worst.clrBase, worst.wsMax,
                worst.palmDeg, qpFails, maxStrain);
    return 0;
}
