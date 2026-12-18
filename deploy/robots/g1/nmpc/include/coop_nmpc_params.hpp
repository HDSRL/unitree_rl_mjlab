#ifndef COOP_NMPC_PARAMS_HPP
#define COOP_NMPC_PARAMS_HPP

// Parameters of the centralized kinematic CBF-NMPC for two G1s carrying one box.
// This is a line-by-line copy of the advisor's g1_params.m (nmpc/matlab/g1_params.m).
// The same numbers are used by
//   - the formulation program (g1_coop_nmpc_formulation), which bakes them into the solver .so
//   - the runtime class CoopNMPC and the coordinator g1_coop_nmpc.
// If you change a number here, run the formulation program again to rebuild the .so files.
// The scenario (obstacles, payload reference, Tsim) is NOT here: it is a YAML file in
// nmpc/scenarios/ (advisor.yaml = the obstacles and reference of g1_params.m) and reaches
// the solver as parameters, so one .so serves every scenario.
//
// Hand ordering used everywhere:  h = 0:(1,L)  1:(1,R)  2:(2,L)  3:(2,R)
// (MATLAB counts from 1, C++ from 0: MATLAB hand h is C++ hand h-1.)
//
// State  x (66):  [b1(3); b2(3); p1L(3); vec(R1L)(9); p1R; R1R; p2L; R2L; p2R; R2R; po(3); vec(Ro)(9)]
// Input  u (36):  [uB1(3); u1L(6); u1R(6); uB2(3); u2L(6); u2R(6); uo(6)]
// vec(R) stacks the COLUMNS of R (MATLAB's R(:)), so R(row, col) = vecR[3 * col + row].

#include <cmath>
#include <string>

#define COOP_NX 66      // state size
#define COOP_NU 36      // input size
#define COOP_NREF 18    // reference per node: [po_d(3); vec(Ro_d)(9); uo_d(6)]
#define COOP_NHANDS 4
#define COOP_NPAYSPH 4  // payload spheres (M)
#define COOP_NOBS_SLOTS 6  // obstacle slots of the NLP (L): each step the coordinator puts the
                           // nearest obstacles of the scenario in them; unused slots are off
#define COOP_NOBS_PAR 5    // parameters per slot: x, y, z, radius, active (1 = on, 0 = off)

struct CoopNMPCParams
{
    // Horizon (Tsim is in the scenario)
    double Ts;          // sampling time [s]
    int N;              // prediction horizon (N * Ts = 2 s)

    // Robots
    double zbar[2];     // constant pelvis heights [m]
    int rob[4];         // robot index (0 or 1) of each hand
    int side[4];        // 0 = left, 1 = right
    double b1_0[3];     // initial base poses (x, y, psi)
    double b2_0[3];

    // Payload and rigid grasps
    double box[3];      // payload half-dimensions [m]
    double po0[3];      // initial payload position
    double r[4][3];     // grasp positions in the payload frame, one row per hand
    double Qyaw[4];     // grasp orientations in the payload frame: Q{h} = Rz(Qyaw[h])

    // Preferred pelvis-relative hand poses and workspace ellipsoids
    double xibar[4][3];
    // Rbar{h} = identity for every hand (as in g1_params.m), so it is not stored.
    double wsAxes[3];   // ellipsoid semi-axes [m]; Pws = diag(1 / ax^2)

    // Collision envelopes
    double torsoOff[3]; // torso sphere center in the pelvis frame
    double rhoH, rhoT, delI;          // Type I
    double a[4][3];                   // Type II payload sphere centers (payload frame), one row per sphere
    double rhom, delII;
    double rhomV;                     // vertical half-size of each payload piece (= rhom: the advisor's
                                      // spheres; smaller: flattened ellipsoids for a flat box)
    double delIII;                    // Type III
    bool useBaseCbf;                  // Type V: base-obstacle, base-base
    double rhoB, delV;

    // Static obstacles (spheres for Types II, III; vertical cylinders for Type V): in the scenario.

    // Discrete CBF decay rates beta_j in (0, 1], per class I..V
    double beta[5];

    // Command bounds
    double uB_lb[3];    // base (vx, vy, wz), body frame
    double uB_ub[3];
    double uo_max[6];   // virtual payload twist limits
    double cmd_max[6];  // pelvis-frame hand command bound (same for all 4 hands): [lin(3); ang(3)]

    // Cost weights (diagonals)
    double Qo[6];
    bool rotErrTrace;   // payload orientation cost: true = Qo_rot (3 - tr Re), false = the advisor's |0.5 vee(Re - Re^T)|^2
    double palmMaxDeg;  // each palm's orientation relative to its robot's heading: at most this from the carry pose (0 = off)
    double betaPalm;    // decay rate of that constraint (like the barriers' beta)
    double Wo;          // Wo = Wo * eye(6)
    double Qh[6];       // per-hand manipulation error weight
    double WB[3];
    double WH;          // WH = WH * eye(6)
    double wduBase, wduHand, wduPayload;  // wdu = [1 (base), 0.05 (hands), ...] per input group
    double wT;          // terminal cost scale

    // Payload reference: in the scenario.

    // IPOPT
    int ipoptMaxIter;
    double ipoptTol;
};

// Box center above the palm plane [m]: sim calibration calib_rest.yaml (the box settled at
// 0.142 m, equal force on the four palms).
#define CARRY_BOX_DZ 0.14

// The numbers of g1_params.m (the advisor's), except the grasp geometry: the hardware carry pose.
// Carry pose = the policy's "up" preset (deploy.yaml of hands/v25_27dof): palms at x 0.28,
// y +-0.13 in front of the pelvis, turned 45 deg up-and-in, the pose of the single-robot hardware
// tests. The lab's box (0.59 x 0.385 x 0.165 m, 1.5 kg) rests on the four palms, taped on, so the
// hands are 0.26 m apart under it, near its ends (x +-0.25), and each pelvis is 0.25 + 0.28 =
// 0.53 m from the box center. (The advisor's: palms on the box corners 0.40 m apart, pelvises at
// 0.60 m: git history up to b760417.)
inline CoopNMPCParams defaultCoopNMPCParams()
{
    CoopNMPCParams P;

    // Horizon
    P.Ts = 0.10;
    P.N = 20;

    // Robots
    P.zbar[0] = 0.75; P.zbar[1] = 0.75;
    const int rob[4] = {0, 0, 1, 1};
    const int side[4] = {0, 1, 0, 1};
    for (int h = 0; h < 4; h++) { P.rob[h] = rob[h]; P.side[h] = side[h]; }
    P.b1_0[0] = -0.53; P.b1_0[1] = 0.0; P.b1_0[2] = 0.0;
    P.b2_0[0] =  0.53; P.b2_0[1] = 0.0; P.b2_0[2] = M_PI;

    // Payload (the lab's box, half sizes) and the grasps: palm points in the payload frame
    P.box[0] = 0.295; P.box[1] = 0.1925; P.box[2] = 0.0825;
    P.po0[0] = 0.0; P.po0[1] = 0.0; P.po0[2] = 0.85;
    const double r[4][3] = {{-0.25,  0.13, 0.0},
                            {-0.25, -0.13, 0.0},
                            { 0.25, -0.13, 0.0},
                            { 0.25,  0.13, 0.0}};
    const double Qyaw[4] = {0.0, 0.0, M_PI, M_PI};   // Q = {eye(3), eye(3), Rz(pi), Rz(pi)}
    for (int h = 0; h < 4; h++) {
        for (int i = 0; i < 3; i++) P.r[h][i] = r[h][i];
        P.Qyaw[h] = Qyaw[h];
    }

    // Preferred pelvis-relative hand poses (the "up" preset; hands at 0.85 m = zbar + 0.10) and
    // workspace ellipsoids. Sideways +-0.08 m (advisor: 0.12): wider would let a palm reach the
    // robot's centerline, outside the command monitor's box.
    const double xiL[3] = {0.28,  0.13, 0.10};
    const double xiR[3] = {0.28, -0.13, 0.10};
    for (int i = 0; i < 3; i++) {
        P.xibar[0][i] = xiL[i]; P.xibar[1][i] = xiR[i];
        P.xibar[2][i] = xiL[i]; P.xibar[3][i] = xiR[i];
    }
    // 2026-12-16: forward / back 0.15 -> 0.10 and sideways 0.08 -> 0.05 m, so the box cannot lead the bases by
    // more than ~5 cm sideways / ~10 cm fore-aft (the real bases walk at ~0.5-0.65 of the command and the arms
    // filled the gap). Not tighter fore-aft: over the 0.90 m posts the +10 cm lift (z) and the ~4 cm step back
    // (x) must fit in the same ellipsoid.
    P.wsAxes[0] = 0.10; P.wsAxes[1] = 0.05; P.wsAxes[2] = 0.12;

    // Collision envelopes
    P.torsoOff[0] = 0.0; P.torsoOff[1] = 0.0; P.torsoOff[2] = 0.25;
    P.rhoH = 0.05; P.rhoT = 0.17; P.delI = 0.05;
    // Payload collision pieces (Type II): flattened ellipsoids at the box (CARRY_BOX_DZ above the
    // palm plane), 0.23 m wide and 0.15 m tall: together they cover the box, corners included (any
    // obstacle the barriers allow stays >= 4.7 cm from it), without the extra height of the
    // advisor's 0.17 m spheres (needed to pass over or under an obstacle). Margin 5 cm: 3 cm left
    // only 0.2-0.6 cm over a post with the walking robots.
    const double a[4][3] = {{ 0.125,  0.10, CARRY_BOX_DZ},
                            { 0.125, -0.10, CARRY_BOX_DZ},
                            {-0.125,  0.10, CARRY_BOX_DZ},
                            {-0.125, -0.10, CARRY_BOX_DZ}};
    for (int m = 0; m < 4; m++) for (int i = 0; i < 3; i++) P.a[m][i] = a[m][i];
    P.rhom = 0.23; P.delII = 0.05;
    P.rhomV = 0.15;
    P.delIII = 0.05;
    P.useBaseCbf = true;
    P.rhoB = 0.25; P.delV = 0.05;

    // Static obstacles and the payload reference: nmpc/scenarios/*.yaml

    // Discrete CBF decay rates
    for (int c = 0; c < 5; c++) P.beta[c] = 0.3;

    // Command bounds
    // 2026-12-16: walking commands +-0.3 m/s forward / back and sideways (was +0.6 / -0.4 and +-0.3; +-0.2 tried),
    // the same horizontal limit as the box (uo_max), so the plan never asks the box to move faster than the
    // bases may. The real robots walk sideways at ~0.13-0.15 m/s at a 0.3 command.
    const double uB_lb[3] = {-0.30, -0.30, -0.80};
    const double uB_ub[3] = { 0.30,  0.30,  0.80};
    for (int i = 0; i < 3; i++) { P.uB_lb[i] = uB_lb[i]; P.uB_ub[i] = uB_ub[i]; }
    // Payload twist limits [m/s, rad/s]. (2026-12-16: tried 0.18 / 0.25 and 0.12 / 0.20 to keep the box from
    // leading the slow real bases; the lead is now bounded by the hand workspace instead, see wsAxes.)
    const double uo_max[6] = {0.3, 0.3, 0.5, 0.6, 0.6, 0.6};   // horizontal 0.3 m/s = the walking-command limit
    const double cmd_max[6] = {0.6, 0.6, 0.6, 1.5, 1.5, 1.5};
    for (int i = 0; i < 6; i++) { P.uo_max[i] = uo_max[i]; P.cmd_max[i] = cmd_max[i]; }

    // Cost weights
    const double Qo[6] = {40, 40, 40, 10, 10, 10};
    const double Qh[6] = {5, 5, 5, 0.5, 0.5, 0.5};
    for (int i = 0; i < 6; i++) { P.Qo[i] = Qo[i]; P.Qh[i] = Qh[i]; }
    // Payload orientation error. The advisor's 0.5 vee(Re - Re^T) is sin(theta) times the axis: its cost is
    // largest at 90 deg and ZERO at 180 deg, so a formation blocked by an obstacle could turn the box 180 deg
    // for free (sims and hardware of 2026-12-16 / 17). 3 - tr(Re) = 2 (1 - cos theta) for a turn theta about one
    // axis: the same as theta^2 for small turns (same tuning), largest at 180 deg. Needs all three rotation
    // weights equal (it weights the angle, not each axis). 2026-12-17.
    P.rotErrTrace = true;
    // Palm orientation limit (2026-12-18): the command monitor stops the run when a palm target is more than 35 deg
    // from the carry pose in its robot's heading frame; the NMPC planned such twists when a robot turned away from
    // the box (to get around an obstacle) and the monitor could only refuse them. Now the NLP keeps each palm's
    // rotation relative to its pelvis (R_B^T R_H, identity at the carry pose) within palmMaxDeg, as a decaying
    // constraint (h(x+) >= (1 - betaPalm) h(x), h = tr(R_B^T R_H) - 1 - 2 cos(palmMaxDeg)). 25 deg leaves room for
    // the measured grasp-zeroing offsets (up to ~10 deg) under the monitor's 35.
    P.palmMaxDeg = 25.0;
    P.betaPalm = 0.3;
    P.Wo = 0.05;
    P.WB[0] = 0.2; P.WB[1] = 0.2; P.WB[2] = 0.2;
    P.WH = 0.01;
    P.wduBase = 1.0; P.wduHand = 0.05; P.wduPayload = 0.5;
    P.wT = 10.0;

    // IPOPT: a fixed budget of 4 iterations per solve. The tolerance is set so small that IPOPT
    // never finishes early, so every solve runs all 4 (constant time, easier to debug).
    P.ipoptMaxIter = 4;
    P.ipoptTol = 1e-10;
    return P;
}


#endif
