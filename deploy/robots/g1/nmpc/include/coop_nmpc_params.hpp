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

// Fill the struct with the numbers of g1_params.m.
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
    P.b1_0[0] = -0.60; P.b1_0[1] = 0.0; P.b1_0[2] = 0.0;
    P.b2_0[0] =  0.60; P.b2_0[1] = 0.0; P.b2_0[2] = M_PI;

    // Payload and rigid grasps
    P.box[0] = 0.25; P.box[1] = 0.20; P.box[2] = 0.05;
    P.po0[0] = 0.0; P.po0[1] = 0.0; P.po0[2] = 0.85;
    const double r[4][3] = {{-0.25,  0.20, 0.0},
                            {-0.25, -0.20, 0.0},
                            { 0.25, -0.20, 0.0},
                            { 0.25,  0.20, 0.0}};
    const double Qyaw[4] = {0.0, 0.0, M_PI, M_PI};   // Q = {eye(3), eye(3), Rz(pi), Rz(pi)}
    for (int h = 0; h < 4; h++) {
        for (int i = 0; i < 3; i++) P.r[h][i] = r[h][i];
        P.Qyaw[h] = Qyaw[h];
    }

    // Preferred pelvis-relative hand poses and workspace ellipsoids
    const double xiL[3] = {0.35,  0.20, 0.10};
    const double xiR[3] = {0.35, -0.20, 0.10};
    for (int i = 0; i < 3; i++) {
        P.xibar[0][i] = xiL[i]; P.xibar[1][i] = xiR[i];
        P.xibar[2][i] = xiL[i]; P.xibar[3][i] = xiR[i];
    }
    P.wsAxes[0] = 0.15; P.wsAxes[1] = 0.12; P.wsAxes[2] = 0.12;

    // Collision envelopes
    P.torsoOff[0] = 0.0; P.torsoOff[1] = 0.0; P.torsoOff[2] = 0.25;
    P.rhoH = 0.05; P.rhoT = 0.17; P.delI = 0.05;
    const double a[4][3] = {{ 0.125,  0.10, 0.0},
                            { 0.125, -0.10, 0.0},
                            {-0.125,  0.10, 0.0},
                            {-0.125, -0.10, 0.0}};
    for (int m = 0; m < 4; m++) for (int i = 0; i < 3; i++) P.a[m][i] = a[m][i];
    P.rhom = 0.17; P.delII = 0.05;
    P.rhomV = P.rhom;                 // spheres, as in g1_params.m
    P.delIII = 0.05;
    P.useBaseCbf = true;
    P.rhoB = 0.25; P.delV = 0.05;

    // Static obstacles and the payload reference: nmpc/scenarios/advisor.yaml

    // Discrete CBF decay rates
    for (int c = 0; c < 5; c++) P.beta[c] = 0.3;

    // Command bounds
    const double uB_lb[3] = {-0.40, -0.30, -0.80};
    const double uB_ub[3] = { 0.60,  0.30,  0.80};
    for (int i = 0; i < 3; i++) { P.uB_lb[i] = uB_lb[i]; P.uB_ub[i] = uB_ub[i]; }
    const double uo_max[6] = {0.5, 0.5, 0.5, 0.6, 0.6, 0.6};
    const double cmd_max[6] = {0.6, 0.6, 0.6, 1.5, 1.5, 1.5};
    for (int i = 0; i < 6; i++) { P.uo_max[i] = uo_max[i]; P.cmd_max[i] = cmd_max[i]; }

    // Cost weights
    const double Qo[6] = {40, 40, 40, 10, 10, 10};
    const double Qh[6] = {5, 5, 5, 0.5, 0.5, 0.5};
    for (int i = 0; i < 6; i++) { P.Qo[i] = Qo[i]; P.Qh[i] = Qh[i]; }
    P.Wo = 0.05;
    P.WB[0] = 0.2; P.WB[1] = 0.2; P.WB[2] = 0.2;
    P.WH = 0.01;
    P.wduBase = 1.0; P.wduHand = 0.05; P.wduPayload = 0.5;
    P.wT = 10.0;

    // IPOPT
    P.ipoptMaxIter = 50;
    P.ipoptTol = 1e-4;
    return P;
}

// Grasp layouts: where each palm sits on the box (r, in the payload frame) and where each hand
// prefers to be relative to its pelvis (xibar). "advisor" = g1_params.m (all palms on the box
// corners, facing each other). "side_palm" = rubber dummy hands, no grasp: each robot presses its
// LEFT palm on a long side face of the box and holds its RIGHT palm up under the box (the palm
// turn is done by the coordinator, palm_tilt_deg in the scenario; the NMPC's hand frame is
// unchanged). Box 0.58 x 0.31 x 0.10 m; the rubber palm surface is 4.5 cm from the palm point.
// Each layout has its own solver files: g1_coop_nmpc_nlp_<layout>.so ("advisor": no suffix).
inline bool applyGraspLayout(CoopNMPCParams& P, const std::string& layout)
{
    if (layout == "advisor") return true;
    if (layout == "tape") {
        // Taped cradle box (advisor_tape.yaml): grasp points as g1_params.m, but the payload's
        // collision pieces (Type II) sit at the box, 0.13 m above the palm plane (the payload
        // frame), and are flattened ellipsoids, 0.23 m wide and 0.15 m tall: together they cover
        // the lab's 0.59 x 0.385 x 0.165 m box, corners included (any obstacle the barriers allow
        // stays >= 4.7 cm from the box), without the extra height of 0.17 m spheres.
        P.box[0] = 0.295; P.box[1] = 0.1925; P.box[2] = 0.0825;
        for (int m = 0; m < 4; m++) P.a[m][2] = 0.13;
        P.rhom = 0.23;
        P.rhomV = 0.15;
        P.delII = 0.05;                   // 3 cm left only 0.2-0.6 cm over a post with the real robots
        return true;
    }
    if (layout == "side_palm") {
        const double r[4][3] = {{-0.25,  0.20,  0.0},     // A left:  on the +y side face
                                {-0.25, -0.08, -0.095},   // A right: palm up under the box (4.5 cm palm + 5 cm half height)
                                { 0.25, -0.20,  0.0},     // B left:  on the -y side face
                                { 0.25,  0.08, -0.095}};  // B right: palm up under the box
        for (int h = 0; h < 4; h++) {
            for (int i = 0; i < 3; i++) P.r[h][i] = r[h][i];
            // Preferred pelvis-relative pose = this grasp with the pelvis 0.6 m from the box center
            // (as in g1_params.m): x 0.35, lateral and height from r. In each robot's own frame the
            // left hand is at +y; height relative to zbar (0.75) with the box at 0.85.
            const double lateral = (h % 2 == 0) ? std::fabs(r[h][1]) : -std::fabs(r[h][1]);
            P.xibar[h][0] = 0.35;
            P.xibar[h][1] = lateral;
            P.xibar[h][2] = 0.10 + r[h][2];
        }
        return true;
    }
    return false;
}

inline std::string layoutSuffix(const std::string& layout)
{
    return layout == "advisor" ? std::string("") : "_" + layout;
}

#endif
