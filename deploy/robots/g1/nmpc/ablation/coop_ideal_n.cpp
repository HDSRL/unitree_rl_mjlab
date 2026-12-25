// coop_ideal_n: the --ideal loop (perfect plant, no robots, no simulator) for an N-robot team, for the solve-time
// comparison of the 3-robot milestone (branch ablations_ral). Same IPOPT options, warm start, plant (Fd, then the
// hands put back on the grasp) and obstacle-slot logic as the two-robot code (CoopNMPC, g1_coop_nmpc --ideal,
// CoopScenario::updateSlots), with the sizes taken from the team geometry (coop_geom_n.hpp) and the solver.
//
//   ./coop_ideal_n --robots R --scenario S [--solver NAME] [--tag T] [--out results.csv]
//        solver default: g1_coop_nmpc (R = 2, the deployed one) / g1_coop3_nmpc (R = 3), files NAME_nlp.so, NAME_funcs.so
//
// Appends one row per run to the results CSV: solve time median / mean / p95 / max, payload tracking, smallest barrier
// value, NLP size.

#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <casadi/casadi.hpp>

#include "CoopScenario.hpp"
#include "coop_geom_n.hpp"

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

// Re-orthonormalize the payload rotation and put every hand on its rigid grasp (CoopNMPC::projectToGrasp, N robots).
static void projectToGrasp(const CoopGeom& G, std::vector<double>& x)
{
    const int po = G.poIdx();
    Eigen::Matrix3d Ro = rotOf(&x[po + 3]);
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(Ro, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
    D(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant();
    Ro = svd.matrixU() * D * svd.matrixV().transpose();
    putRot(Ro, &x[po + 3]);
    const Eigen::Vector3d p(x[po], x[po + 1], x[po + 2]);
    for (int h = 0; h < G.NH; h++) {
        const int o = 3 * G.R + 12 * h;
        const Eigen::Vector3d ph = p + Ro * Eigen::Vector3d(G.r[h][0], G.r[h][1], G.r[h][2]);
        for (int i = 0; i < 3; i++) x[o + i] = ph[i];
        putRot(Ro * Eigen::AngleAxisd(G.Qyaw[h], Eigen::Vector3d::UnitZ()).toRotationMatrix(), &x[o + 3]);
    }
}

// The K obstacles nearest to the formation (payload and every base), keeping each obstacle in its slot while it stays
// among the nearest (CoopScenario::updateSlots with R bases).
static void updateSlots(const CoopGeom& G, const std::vector<double>& x, const std::vector<std::vector<double>>& obs,
                        int K, std::vector<int>& slot, std::vector<double>& par)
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
        const int o = order[j];
        if (placed[o]) continue;
        for (int l = 0; l < K; l++)
            if (slot[l] < 0) { slot[l] = o; placed[o] = true; break; }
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
    int R = 2;
    std::string solverName, scenario = "advisor", tag = "run", out = "coop_ideal_n_results.csv";
    for (int a = 1; a < argc; a++) {
        const std::string arg = argv[a];
        auto next = [&]() -> std::string {
            if (a + 1 >= argc) { std::cerr << arg << " needs a value" << std::endl; exit(1); }
            return argv[++a];
        };
        if (arg == "--robots") R = std::stoi(next());
        else if (arg == "--solver") solverName = next();
        else if (arg == "--scenario") scenario = next();
        else if (arg == "--tag") tag = next();
        else if (arg == "--out") out = next();
        else { std::cerr << "unknown option " << arg << std::endl; return 1; }
    }
    if (solverName.empty()) solverName = (R == 2) ? "g1_coop_nmpc" : "g1_coop" + std::to_string(R) + "_nmpc";
    const CoopNMPCParams P = defaultCoopNMPCParams();
    const CoopGeom G = makeCoopGeom(R, P);
    const int nx = G.nx(), nu = G.nu();

    // model functions and the solver (CoopNMPC's options: 4 IPOPT iterations, MA57, warm start)
    const std::string nlpLib = solverName + "_nlp.so", funcLib = solverName + "_funcs.so";
    casadi::Function Fd = casadi::external("Fd", funcLib), Hf = casadi::external("Hf", funcLib);
    std::vector<casadi::DM> b = casadi::external("nlp_bounds", funcLib)(std::vector<casadi::DM>{});
    const std::vector<double> lbg = b[0].nonzeros(), ubg = b[1].nonzeros();
    casadi::Dict opts;
    opts["print_time"] = false;
    opts["error_on_fail"] = false;
    opts["ipopt.print_level"] = 0;
    opts["ipopt.sb"] = "yes";
    opts["ipopt.max_iter"] = P.ipoptMaxIter;
    opts["ipopt.tol"] = P.ipoptTol;
    opts["ipopt.acceptable_tol"] = 1e-10;
    opts["ipopt.acceptable_iter"] = 1000;
    opts["ipopt.warm_start_init_point"] = "yes";
    opts["ipopt.mu_init"] = 1e-4;
    opts["ipopt.warm_start_bound_push"] = 1e-6;
    opts["ipopt.warm_start_mult_bound_push"] = 1e-6;
    opts["ipopt.linear_solver"] = "ma57";
    casadi::Function solver = casadi::nlpsol("solver", "ipopt", nlpLib, opts);
    const int nz = static_cast<int>(solver.nnz_in("x0"));
    const int N = (nz - nx) / (nx + nu);
    const int K = (static_cast<int>(solver.nnz_in("p")) - (nx + nu + COOP_NREF * (N + 1))) / COOP_NOBS_PAR;
    if (nx * (N + 1) + nu * N != nz || K < 0) {
        std::cerr << "the solver " << solverName << " does not match " << R << " robots (nx " << nx << ", nu " << nu << ")" << std::endl;
        return 1;
    }
    const int nh = static_cast<int>(Hf.size1_out(0));
    std::printf("robots %d | solver %s | %d variables, %zu constraints, %d barriers per node, N = %d, %d slots\n", R,
                solverName.c_str(), nz, lbg.size(), nh, N, K);

    std::string scenPath = scenario;
    if (scenPath.size() < 5 || scenPath.substr(scenPath.size() - 5) != ".yaml")
        scenPath = std::string(SCENARIO_DIR) + "/" + scenario + ".yaml";
    CoopScenario scen(scenPath, P.po0);
    const auto& obstacles = scen.obstacles();
    const int nsim = static_cast<int>(std::lround(scen.tsim() / P.Ts));

    // initial state: bases, payload at po0 (level), hands on the grasps
    std::vector<double> x(nx, 0.0);
    for (int i = 0; i < R; i++)
        for (int k = 0; k < 3; k++) x[3 * i + k] = G.b0[i][k];
    for (int k = 0; k < 3; k++) x[G.poIdx() + k] = P.po0[k];
    putRot(Eigen::Matrix3d::Identity(), &x[G.poIdx() + 3]);
    projectToGrasp(G, x);

    std::vector<double> xSol(nx * (N + 1), 0.0), uSol(nu * N, 0.0), lam(lbg.size(), 0.0), uPrev(nu, 0.0);
    std::vector<int> slot(K, -1);
    std::vector<double> obsPar, ref, times, h(nh);
    double ref0[COOP_NREF];
    double sumE2 = 0.0, maxE = 0.0, minH = 1e9;
    int solved = 0;
    bool first = true;
    for (int k = 0; k < nsim; k++) {
        const double t = k * P.Ts;
        scen.referenceHorizon(t, P.Ts, N, ref);
        updateSlots(G, x, obstacles, K, slot, obsPar);
        // warm start (main_g1_coop_nmpc.m): shift the previous solution
        std::vector<double> z0(nz);
        for (int kk = 0; kk <= N; kk++)
            for (int i = 0; i < nx; i++)
                z0[nx * kk + i] = first ? x[i] : (kk == 0 ? x[i] : xSol[nx * std::min(kk + 1, N) + i]);
        for (int kk = 0; kk < N; kk++)
            for (int i = 0; i < nu; i++) z0[nx * (N + 1) + nu * kk + i] = first ? 0.0 : uSol[nu * std::min(kk + 1, N - 1) + i];
        first = false;
        std::vector<double> p(x);
        p.insert(p.end(), uPrev.begin(), uPrev.end());
        p.insert(p.end(), ref.begin(), ref.end());
        p.insert(p.end(), obsPar.begin(), obsPar.end());
        casadi::DMDict arg;
        arg["x0"] = z0;
        arg["p"] = p;
        arg["lbg"] = lbg;
        arg["ubg"] = ubg;
        arg["lam_g0"] = lam;
        const auto t0 = std::chrono::steady_clock::now();
        casadi::DMDict res = solver(arg);
        times.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        const casadi::Dict st = solver.stats();
        const bool ok = st.at("success").as_bool() || st.at("return_status").as_string() == "Maximum_Iterations_Exceeded";
        if (ok) {
            solved++;
            const std::vector<double> zz = res.at("x").nonzeros();
            std::copy(zz.begin(), zz.begin() + nx * (N + 1), xSol.begin());
            std::copy(zz.begin() + nx * (N + 1), zz.end(), uSol.begin());
            lam = res.at("lam_g").nonzeros();
        } else {
            std::fill(uSol.begin(), uSol.end(), 0.0);
            std::fill(lam.begin(), lam.end(), 0.0);
            for (int kk = 0; kk <= N; kk++) std::copy(x.begin(), x.end(), xSol.begin() + nx * kk);
        }
        std::copy(uSol.begin(), uSol.begin() + nu, uPrev.begin());
        // metrics at the state the solve started from
        scen.reference(t, ref0);
        const double e = std::sqrt(std::pow(x[G.poIdx()] - ref0[0], 2) + std::pow(x[G.poIdx() + 1] - ref0[1], 2) +
                                   std::pow(x[G.poIdx() + 2] - ref0[2], 2));
        if (k > 0) { sumE2 += e * e; maxE = std::max(maxE, e); }
        Hf(std::vector<const double*>{x.data(), obsPar.data()}, std::vector<double*>{h.data()});
        for (size_t i = 0; i < h.size(); i++) {
            // env COOP_IDEAL_WHY=1: print each new lowest barrier (index in the formulation's order: I, II, III, IV, Vo, Vb)
            if (h[i] < minH && h[i] < 0.0 && std::getenv("COOP_IDEAL_WHY"))
                std::cout << "  min h " << h[i] << " at t " << t << " s, barrier " << i << std::endl;
            minH = std::min(minH, h[i]);
        }
        if (std::getenv("COOP_IDEAL_WHY") && std::string(std::getenv("COOP_IDEAL_WHY")) == "2") {
            // per step: solver status, payload, bases (first 3 states of each robot block: x, y, yaw), lowest barrier
            const auto mi = std::min_element(h.begin(), h.end());
            std::cout << "  t " << t << " " << st.at("return_status").as_string() << " po " << x[G.poIdx()] << " "
                      << x[G.poIdx() + 1] << " " << x[G.poIdx() + 2];
            for (int i = 0; i < G.R; i++) std::cout << " | b" << i << " " << x[27 * i] << " " << x[27 * i + 1];
            std::cout << " | h " << *mi << " @" << (mi - h.begin()) << std::endl;
        }
        // plant: ideal tracking over one step, then the hands back on the grasp
        std::vector<double> xn(nx);
        Fd(std::vector<const double*>{x.data(), uSol.data()}, std::vector<double*>{xn.data()});
        x = xn;
        projectToGrasp(G, x);
    }
    scen.reference(nsim * P.Ts, ref0);
    const double finalErr = std::sqrt(std::pow(x[G.poIdx()] - ref0[0], 2) + std::pow(x[G.poIdx() + 1] - ref0[1], 2) +
                                      std::pow(x[G.poIdx() + 2] - ref0[2], 2));
    std::vector<double> s = times;
    std::sort(s.begin(), s.end());
    auto pct = [&](double q) { return s[std::min(s.size() - 1, static_cast<size_t>(q * (s.size() - 1) + 0.5))]; };
    double mean = 0.0;
    for (double v : times) mean += v;
    mean /= times.size();
    const double rms = std::sqrt(sumE2 / std::max(1, nsim - 1));
    std::printf("[%s] robots %d %s | %d/%d solved | solve median %.1f mean %.1f p95 %.1f max %.1f ms | tracking rms %.3f "
                "max %.3f final %.3f m | min h %.4f\n", tag.c_str(), R, scen.name().c_str(), solved, nsim, pct(0.5), mean,
                pct(0.95), s.back(), rms, maxE, finalErr, minH);
    const bool newFile = !std::filesystem::exists(out);
    std::ofstream f(out, std::ios::app);
    if (newFile)
        f << "tag,robots,scenario,variables,constraints,barriers,steps,solved,solve_med_ms,solve_mean_ms,solve_p95_ms,"
             "solve_max_ms,track_rms_m,track_max_m,final_err_m,min_h\n";
    f << tag << "," << R << "," << scen.name() << "," << nz << "," << lbg.size() << "," << nh << "," << nsim << ","
      << solved << "," << pct(0.5) << "," << mean << "," << pct(0.95) << "," << s.back() << "," << rms << "," << maxE
      << "," << finalErr << "," << minH << "\n";
    return 0;
}
