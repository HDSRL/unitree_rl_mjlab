#ifndef COOP_NMPC_HPP
#define COOP_NMPC_HPP

// Runtime side of the centralized kinematic CBF-NMPC (the advisor's main_g1_coop_nmpc.m).
// It loads the two shared libraries written by g1_coop_nmpc_formulation:
//   g1_coop_nmpc_nlp.so    -> IPOPT solver (MA57)
//   g1_coop_nmpc_funcs.so  -> Fd, Hf, Gres, Cmd, nlp_bounds
// and keeps the warm start between solves exactly like the MATLAB loop:
//   X guess = [x_now, X*(:,3:end), X*(:,end)],  U guess = [U*(:,2:end), U*(:,end)],
//   previous constraint multipliers, uprev = last applied input.
// A failed solve gives the zero command (stop) and a cold multiplier start, as in MATLAB.
//
// Vectors with several nodes are stored column after column (MATLAB order):
//   X: 66 x (N+1) -> X[66 * k + i],  U: 36 x N -> U[36 * k + i],  REF: 18 x (N+1).
// Obstacles reach the solver as COOP_NOBS_SLOTS slots of (x, y, z, radius, active): see
// CoopScenario::updateSlots().
// The grasp points r_h (params().r: where each palm holds the box, payload frame): nominal
// (coop_nmpc_params.hpp) until setGraspPoints() changes them, e.g. to the grasp measured once the
// box is on the hands. projectToGrasp() puts the hands on them, and the solver keeps them there (its
// model uses the lever arm p_h - p_o of the state, not r_h); graspResidualInf() checks against them.

#include <casadi/casadi.hpp>
#include <string>
#include <vector>

#include "coop_nmpc_params.hpp"

class CoopNMPC
{
private:
    CoopNMPCParams params_;

    casadi::Function solver_;   // IPOPT, built from g1_coop_nmpc_nlp.so
    casadi::Function fd_;       // model:   (x, u) -> x_next
    casadi::Function hf_;       // barriers: x -> h (nh)
    casadi::Function gres_;     // grasp residual: (x, grasp points) -> 24
    casadi::Function cmd_;      // pelvis-frame hand commands: (x, u) -> 24

    std::vector<double> lbg_, ubg_;   // constraint bounds of the NLP
    std::vector<double> cls_;         // barrier class (1..5) of each barrier
    int nh_;                          // barriers per node
    int nSlots_;                      // obstacle slots of this .so (COOP_NOBS_SLOTS unless built for an ablation)

    // Warm start and last solution
    bool firstSolve_;
    std::vector<double> xSol_;        // X*, 66 x (N+1)
    std::vector<double> uSol_;        // U*, 36 x N
    std::vector<double> lamG_;        // constraint multipliers
    double uPrev_[COOP_NU];           // last applied input (u_{-1} of the NLP)

    // Statistics of the last solve
    double solveMs_;
    int iterations_;
    std::string status_;

public:
    // nlpLib, funcLib: paths of the two .so files. Prints and exits if one cannot be loaded.
    // linearSolver: "ma57" (default) or "mumps" (what the MATLAB run used).
    // Ablations (branch ablations_ral): the horizon N and the number of obstacle slots are read from the .so;
    // maxIter / tol > 0 override params().ipoptMaxIter / ipoptTol (e.g. 100 / 1e-6 for converged solves).
    CoopNMPC(const std::string& nlpLib, const std::string& funcLib, const std::string& linearSolver = "ma57",
             int maxIter = -1, double tol = -1.0);
    int numSlots() const { return nSlots_; }
    int numConstraints() const { return static_cast<int>(lbg_.size()); }
    int numVariables() const { return COOP_NX * (params_.N + 1) + COOP_NU * params_.N; }

    // Forget the warm start: the next solve starts like the first step of the MATLAB loop.
    void reset();

    // The grasp points r_h [m], payload frame, hand h = 0..3 (1L, 1R, 2L, 2R). Takes effect at the next
    // solve. Call reset() too if a solution with the old ones is still in the warm start.
    void setGraspPoints(const double r[4][3]);

    // One NMPC solve from the measured state x (already on the grasp manifold) with the
    // payload reference at the N+1 nodes (18 x (N+1)) and the obstacle slots (5 per slot).
    // Returns true if IPOPT converged.
    // On failure the solution is the zero command and the predicted states stay at x.
    bool solve(const double x[COOP_NX], const std::vector<double>& ref, const std::vector<double>& obs);

    // Results of the last solve.
    void firstInput(double u0[COOP_NU]) const;          // u*_0 (the command to apply)
    void predictedState(int k, double xk[COOP_NX]) const;  // X*(:, k), k = 0..N
    double lastSolveMs() const { return solveMs_; }
    int lastIterations() const { return iterations_; }
    const std::string& lastStatus() const { return status_; }

    // Model functions (same as the CasADi Functions of build_g1_nmpc.m).
    void model(const double x[COOP_NX], const double u[COOP_NU], double xNext[COOP_NX]) const;
    void barriers(const double x[COOP_NX], const std::vector<double>& obs, double* h) const;  // nh numbers
    double graspResidualInf(const double x[COOP_NX]) const;          // || Gres(x) ||_inf
    void handCommands(const double x[COOP_NX], const double u[COOP_NU], double cmd[24]) const;
    int numBarriers() const { return nh_; }
    const std::vector<double>& barrierClasses() const { return cls_; }

    // Helpers of main_g1_coop_nmpc.m
    void initialState(double x[COOP_NX]) const;     // bases b1_0, b2_0, payload at po0, hands on the grasps
    void projectToGrasp(double x[COOP_NX]) const;   // re-orthonormalize Ro, put the hands on the rigid grasps
    // (The payload reference is in CoopScenario.)

    const CoopNMPCParams& params() const { return params_; }
};

#endif
