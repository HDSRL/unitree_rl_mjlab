#include "CoopNMPC.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>

// A rotation about z as an Eigen matrix.
static Eigen::Matrix3d rotZ(double a)
{
    Eigen::Matrix3d R;
    R << std::cos(a), -std::sin(a), 0,
         std::sin(a),  std::cos(a), 0,
         0,            0,           1;
    return R;
}

// x stores a rotation as 9 numbers, column after column (MATLAB R(:)).
static Eigen::Matrix3d readRot(const double* v)
{
    Eigen::Matrix3d R;
    for (int col = 0; col < 3; col++)
        for (int row = 0; row < 3; row++)
            R(row, col) = v[3 * col + row];
    return R;
}

static void writeRot(const Eigen::Matrix3d& R, double* v)
{
    for (int col = 0; col < 3; col++)
        for (int row = 0; row < 3; row++)
            v[3 * col + row] = R(row, col);
}

// Exit with a message if a file is missing: casadi's own error for a bad .so path is long.
static void requireFile(const std::string& path)
{
    std::ifstream f(path);
    if (!f.good()) {
        std::cerr << "CoopNMPC: cannot open " << path
                  << " (run ./g1_coop_nmpc_formulation in deploy/robots/g1/build first)" << std::endl;
        exit(1);
    }
}

CoopNMPC::CoopNMPC(const std::string& nlpLib, const std::string& funcLib, const std::string& linearSolver,
                   int maxIter, double tol)
{
    params_ = defaultCoopNMPCParams();
    if (maxIter > 0) params_.ipoptMaxIter = maxIter;
    if (tol > 0) params_.ipoptTol = tol;
    requireFile(nlpLib);
    requireFile(funcLib);

    // 1. Model functions and NLP bounds from the second library.
    fd_ = casadi::external("Fd", funcLib);
    hf_ = casadi::external("Hf", funcLib);
    gres_ = casadi::external("Gres", funcLib);
    cmd_ = casadi::external("Cmd", funcLib);
    casadi::Function bounds = casadi::external("nlp_bounds", funcLib);
    std::vector<casadi::DM> b = bounds(std::vector<casadi::DM>{});
    lbg_ = b[0].nonzeros();
    ubg_ = b[1].nonzeros();
    casadi::Function classes = casadi::external("barrier_class", funcLib);
    cls_ = classes(std::vector<casadi::DM>{})[0].nonzeros();
    nh_ = static_cast<int>(hf_.size1_out(0));

    // 2. The IPOPT solver over the generated NLP functions. Same options as build_g1_nmpc.m,
    //    with the linear solver chosen here (the advisor's run used MUMPS, the default).
    casadi::Dict opts;
    opts["print_time"] = false;
    opts["error_on_fail"] = false;          // we check stats()["success"] ourselves
    opts["ipopt.print_level"] = 0;
    opts["ipopt.sb"] = "yes";
    opts["ipopt.max_iter"] = params_.ipoptMaxIter;
    opts["ipopt.tol"] = params_.ipoptTol;
    opts["ipopt.acceptable_tol"] = std::min(1e-10, params_.ipoptTol);   // the early "good enough" exit: unreachable too,
    opts["ipopt.acceptable_iter"] = 1000;   // so it never cuts the 4 iterations short
    // Warm start: stay close to the shifted previous primal-dual solution.
    opts["ipopt.warm_start_init_point"] = "yes";
    opts["ipopt.mu_init"] = 1e-4;
    opts["ipopt.warm_start_bound_push"] = 1e-6;
    opts["ipopt.warm_start_mult_bound_push"] = 1e-6;
    opts["ipopt.linear_solver"] = linearSolver;
    solver_ = casadi::nlpsol("solver", "ipopt", nlpLib, opts);

    // Horizon and obstacle slots from the .so (ablations build other N and slot counts):
    // nz = NX (N+1) + NU N, np = NX + NU + NREF (N+1) + NOBS_PAR K.
    const int nz = static_cast<int>(solver_.nnz_in("x0"));
    params_.N = (nz - COOP_NX) / (COOP_NX + COOP_NU);
    const int N = params_.N;
    const int npRest = static_cast<int>(solver_.nnz_in("p")) - (COOP_NX + COOP_NU + COOP_NREF * (N + 1));
    nSlots_ = npRest / COOP_NOBS_PAR;
    if (COOP_NX * (N + 1) + COOP_NU * N != nz || npRest % COOP_NOBS_PAR != 0 || nSlots_ < 0 ||
        static_cast<int>(solver_.nnz_in("lam_g0")) != static_cast<int>(lbg_.size())) {
        std::cerr << "CoopNMPC: the .so files do not match (N = " << N << ", obstacle slots = " << nSlots_
                  << "); run ./g1_coop_nmpc_formulation again" << std::endl;
        exit(1);
    }
    std::cout << "CoopNMPC: " << solver_.nnz_in("x0") << " variables, " << lbg_.size()
              << " constraints, " << nh_ << " barriers per node, N = " << N << ", " << nSlots_
              << " obstacle slots, linear solver " << linearSolver << std::endl;

    xSol_.assign(COOP_NX * (N + 1), 0.0);
    uSol_.assign(COOP_NU * N, 0.0);
    lamG_.assign(lbg_.size(), 0.0);
    reset();
}

void CoopNMPC::setGraspPoints(const double r[4][3])
{
    for (int h = 0; h < 4; h++)
        for (int i = 0; i < 3; i++) params_.r[h][i] = r[h][i];
}

void CoopNMPC::reset()
{
    firstSolve_ = true;
    for (int i = 0; i < COOP_NU; i++) uPrev_[i] = 0.0;
    for (size_t i = 0; i < lamG_.size(); i++) lamG_[i] = 0.0;
    solveMs_ = 0.0;
    iterations_ = 0;
    status_ = "none";
}

bool CoopNMPC::solve(const double x[COOP_NX], const std::vector<double>& ref, const std::vector<double>& obs)
{
    const int N = params_.N;
    if (static_cast<int>(ref.size()) != COOP_NREF * (N + 1) ||
        static_cast<int>(obs.size()) != COOP_NOBS_PAR * nSlots_) {
        std::cerr << "CoopNMPC::solve: ref needs " << COOP_NREF * (N + 1) << " numbers, obs "
                  << COOP_NOBS_PAR * nSlots_ << std::endl;
        exit(1);
    }

    // 1. Initial guess (warm start), as in main_g1_coop_nmpc.m.
    std::vector<double> xGuess(COOP_NX * (N + 1));
    std::vector<double> uGuess(COOP_NU * N);
    if (firstSolve_) {
        // Xg = repmat(x, 1, N+1); Ug = zeros; uprev = zeros; LAM = zeros
        for (int k = 0; k <= N; k++)
            for (int i = 0; i < COOP_NX; i++) xGuess[COOP_NX * k + i] = x[i];
        for (int i = 0; i < COOP_NU * N; i++) uGuess[i] = 0.0;
        firstSolve_ = false;
    } else {
        // Xg = [x, Xs(:,3:end), Xs(:,end)]
        for (int i = 0; i < COOP_NX; i++) xGuess[i] = x[i];
        for (int k = 1; k < N; k++)
            for (int i = 0; i < COOP_NX; i++) xGuess[COOP_NX * k + i] = xSol_[COOP_NX * (k + 1) + i];
        for (int i = 0; i < COOP_NX; i++) xGuess[COOP_NX * N + i] = xSol_[COOP_NX * N + i];
        // Ug = [Us(:,2:end), Us(:,end)]
        for (int k = 0; k < N - 1; k++)
            for (int i = 0; i < COOP_NU; i++) uGuess[COOP_NU * k + i] = uSol_[COOP_NU * (k + 1) + i];
        for (int i = 0; i < COOP_NU; i++) uGuess[COOP_NU * (N - 1) + i] = uSol_[COOP_NU * (N - 1) + i];
    }

    std::vector<double> z0 = xGuess;
    z0.insert(z0.end(), uGuess.begin(), uGuess.end());
    std::vector<double> p(x, x + COOP_NX);                 // p = [x0; uprev; vec(REF); obstacle slots]
    p.insert(p.end(), uPrev_, uPrev_ + COOP_NU);
    p.insert(p.end(), ref.begin(), ref.end());
    p.insert(p.end(), obs.begin(), obs.end());

    casadi::DMDict arg;
    arg["x0"] = z0;
    arg["p"] = p;
    arg["lbg"] = lbg_;
    arg["ubg"] = ubg_;
    arg["lam_g0"] = lamG_;

    // 2. Solve (timed like tic/toc around M.F in MATLAB).
    const auto t0 = std::chrono::steady_clock::now();
    casadi::DMDict res = solver_(arg);
    solveMs_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    const casadi::Dict stats = solver_.stats();
    status_ = stats.at("return_status").as_string();   // read the status first: ok below uses it
    // With a fixed 4 iterations IPOPT always stops at max_iter, and CasADi reports that as
    // success = false. Accept it. Real failures (Infeasible_Problem_Detected, Restoration_Failed,
    // Invalid_Number_Detected) still count as failed, so the zero command is sent.
    const bool ok = stats.at("success").as_bool() || status_ == "Maximum_Iterations_Exceeded";
    iterations_ = stats.count("iter_count") ? stats.at("iter_count").as_int() : -1;

    // 3. Keep the solution, or the fallback: zero command = stop, predicted states = x.
    if (ok) {
        const std::vector<double> z = res.at("x").nonzeros();
        for (int i = 0; i < COOP_NX * (N + 1); i++) xSol_[i] = z[i];
        for (int i = 0; i < COOP_NU * N; i++) uSol_[i] = z[COOP_NX * (N + 1) + i];
        lamG_ = res.at("lam_g").nonzeros();
    } else {
        for (int k = 0; k <= N; k++)
            for (int i = 0; i < COOP_NX; i++) xSol_[COOP_NX * k + i] = x[i];
        for (int i = 0; i < COOP_NU * N; i++) uSol_[i] = 0.0;
        for (size_t i = 0; i < lamG_.size(); i++) lamG_[i] = 0.0;
    }
    // uprev = u0 (what is applied now)
    for (int i = 0; i < COOP_NU; i++) uPrev_[i] = uSol_[i];
    return ok;
}

void CoopNMPC::firstInput(double u0[COOP_NU]) const
{
    for (int i = 0; i < COOP_NU; i++) u0[i] = uSol_[i];
}

void CoopNMPC::predictedState(int k, double xk[COOP_NX]) const
{
    for (int i = 0; i < COOP_NX; i++) xk[i] = xSol_[COOP_NX * k + i];
}

void CoopNMPC::model(const double x[COOP_NX], const double u[COOP_NU], double xNext[COOP_NX]) const
{
    // Raw-pointer call: no DM copies. One pointer per input, one per output.
    fd_(std::vector<const double*>{x, u}, std::vector<double*>{xNext});
}

void CoopNMPC::barriers(const double x[COOP_NX], const std::vector<double>& obs, double* h) const
{
    hf_(std::vector<const double*>{x, obs.data()}, std::vector<double*>{h});
}

double CoopNMPC::graspResidualInf(const double x[COOP_NX]) const
{
    double r[24];
    gres_(std::vector<const double*>{x, &params_.r[0][0]}, std::vector<double*>{r});
    double m = 0.0;
    for (int i = 0; i < 24; i++) m = std::max(m, std::fabs(r[i]));
    return m;
}

void CoopNMPC::handCommands(const double x[COOP_NX], const double u[COOP_NU], double cmd[24]) const
{
    cmd_(std::vector<const double*>{x, u}, std::vector<double*>{cmd});
}

void CoopNMPC::initialState(double x[COOP_NX]) const
{
    for (int i = 0; i < COOP_NX; i++) x[i] = 0.0;
    for (int i = 0; i < 3; i++) {
        x[i] = params_.b1_0[i];
        x[3 + i] = params_.b2_0[i];
        x[54 + i] = params_.po0[i];
    }
    writeRot(Eigen::Matrix3d::Identity(), x + 57);
    projectToGrasp(x);
}

void CoopNMPC::projectToGrasp(double x[COOP_NX]) const
{
    // Re-orthonormalize Ro: the closest rotation matrix, from its SVD (keeps det = +1).
    Eigen::Vector3d po(x[54], x[55], x[56]);
    Eigen::Matrix3d Ro = readRot(x + 57);
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(Ro, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d Usvd = svd.matrixU();
    Eigen::Matrix3d Vsvd = svd.matrixV();
    Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
    D(2, 2) = (Usvd * Vsvd.transpose()).determinant();
    Ro = Usvd * D * Vsvd.transpose();
    writeRot(Ro, x + 57);

    // Put every hand on its rigid grasp: p = po + Ro r,  R = Ro Q.
    for (int h = 0; h < 4; h++) {
        const int o = 6 + h * 12;
        Eigen::Vector3d r(params_.r[h][0], params_.r[h][1], params_.r[h][2]);
        Eigen::Vector3d p = po + Ro * r;
        for (int i = 0; i < 3; i++) x[o + i] = p[i];
        writeRot(Ro * rotZ(params_.Qyaw[h]), x + o + 3);
    }
}
