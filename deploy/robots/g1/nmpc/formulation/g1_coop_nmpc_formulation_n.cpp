// g1_coop_nmpc_formulation_n: the N-robot version (--robots 2 | 3; coop_geom_n.hpp) of g1_coop_nmpc_formulation.
// With --robots 2 it writes the same C code as g1_coop_nmpc_formulation (checked with cmp).
//
// g1_coop_nmpc_formulation: builds the centralized kinematic CBF-NMPC of the advisor's
// build_g1_nmpc.m with CasADi in C++, then writes and compiles two shared libraries:
//
//   g1_coop_nmpc_nlp.so    the NLP functions (cost, constraints, derivatives) that IPOPT
//                          calls. The runtime class CoopNMPC loads it with
//                          nlpsol("solver", "ipopt", "g1_coop_nmpc_nlp.so").
//   g1_coop_nmpc_funcs.so  the model functions used outside the solver: Fd (plant model),
//                          Hf (barriers), Gres (grasp residual), Cmd (pelvis-frame hand
//                          commands) and nlp_bounds (lbg, ubg of the NLP).
//
// The grasp points r_h (where each palm holds the box, payload frame) are not compiled in: the
// model uses the lever arm a_h = p_h - p_o of the state, which equals R_o r_h on the rigid grasp,
// and the discrete model rotates it with the box for ANY a_h (a_h' = exp(Ts wo^) a_h), so the hands
// stay on the grasp they start on. The coordinator puts the hands on the grasp measured when the box
// is on the hands (CoopNMPC::setGraspPoints, projectToGrasp); the solver never needs r_h itself.
// (r_h as a solver parameter instead, 2026-12-11: same results but the extra Jacobian entries made
// MA57's factorization 2-18x slower.) Only Gres, the monitor, takes r_h as an input.
//
// Same split as PayloadAware (multi_a1_payload_nmpccodegen.cpp): this program runs once,
// offline; the controller only loads the .so files. Run it from deploy/robots/g1/build:
//   ./g1_coop_nmpc_formulation    writes g1_coop_nmpc_nlp.so and g1_coop_nmpc_funcs.so
//                                 (parameters: coop_nmpc_params.hpp, the carry pose)
// Each section below names the part of build_g1_nmpc.m it copies.
//
// Ablation options (branch ablations_ral; without options the output is the deployed solver):
//   --name NAME         write NAME_nlp.so / NAME_funcs.so (default g1_coop_nmpc)
//   --N n               horizon nodes (default P.N = 20)
//   --slots K           obstacle slots (default COOP_NOBS_SLOTS = 6)
//   --spheres GxH       payload pieces: a G x H grid over the box top view, each piece the smallest
//                       flattened ellipsoid (height rhomV) that covers its cell (default: the 4 of the params)
//   --drop LIST         leave out barrier types, comma separated: I,II,III,IV,Vo (base-obstacle),
//                       Vb (base-base),VI (palm orientation), or all
//   --cbf-nodes n       barrier rows only for the first n steps of the horizon (default N)
//   --palm-deg D        palm-orientation limit theta_max [deg] (default P.palmMaxDeg = 25)
//   --dwz-max W         hard limit on each robot's turn-rate change per step, |wz_k - wz_{k-1}| <= W [rad/s]
//                       (k = 0: against uprev, the last applied input; the command monitor allows 0.6 rad/s)
//   --qp-filter         also write NAME_qp.so: the data of a one-step (zero-horizon) CBF-QP safety filter
//   --qp-only           only NAME_qp.so (no NLP)

#include <casadi/casadi.hpp>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "coop_nmpc_params.hpp"
#include "coop_geom_n.hpp"

using namespace casadi;

// The team geometry (robots, hands, grasp points): set in main from --robots (coop_geom_n.hpp).
static CoopGeom G;

// ---------------------------------------------------------------- helpers (end of build_g1_nmpc.m)

// hat(w): the 3x3 matrix with hat(w) * v = w x v.
static SX hat(const SX& w)
{
    SX S = SX::zeros(3, 3);
    S(0, 1) = -w(2); S(0, 2) =  w(1);
    S(1, 0) =  w(2); S(1, 2) = -w(0);
    S(2, 0) = -w(1); S(2, 1) =  w(0);
    return S;
}

// vee(S): the inverse of hat, for a skew-symmetric S.
static SX vee(const SX& S)
{
    return SX::vertcat({S(2, 1), S(0, 2), S(1, 0)});
}

// Rotation about z by angle a (works for a symbol or a number).
static SX Rz(const SX& a)
{
    SX R = SX::zeros(3, 3);
    R(0, 0) = cos(a); R(0, 1) = -sin(a);
    R(1, 0) = sin(a); R(1, 1) =  cos(a);
    R(2, 2) = 1;
    return R;
}

// Rodrigues formula with a smooth small-angle branch (no NaN gradients).
// E = exp(hat(W)),  G = E - I - hat(W)
// if_else evaluates BOTH branches, so the exact branch gets theta = 1 when theta is tiny.
static void so3Exp(const SX& W, SX& E, SX& G)
{
    SX th2 = mtimes(W.T(), W);
    SX small = th2 < 1e-8;
    SX th = sqrt(if_else(small, 1, th2));
    SX A = if_else(small, 1 - th2 / 6 + th2 * th2 / 120, sin(th) / th);
    SX B = if_else(small, 0.5 - th2 / 24 + th2 * th2 / 720, (1 - cos(th)) / (th * th));
    SX K = hat(W);
    SX K2 = mtimes(K, K);
    E = SX::eye(3) + A * K + B * K2;
    G = (A - 1) * K + B * K2;
}

// The parts of the 66-state vector (unpack in build_g1_nmpc.m).
struct StateParts
{
    std::vector<SX> b;    // base poses (x, y, psi), per robot
    std::vector<SX> pH;   // hand positions, per hand
    std::vector<SX> RH;   // hand orientations (3x3), per hand
    SX po;      // payload position
    SX Ro;      // payload orientation (3x3)
};

static StateParts unpack(const SX& x)
{
    StateParts S;
    const int R = G.R, NH = G.NH;
    for (int i = 0; i < R; i++) S.b.push_back(x(Slice(3 * i, 3 * i + 3)));
    for (int h = 0; h < NH; h++) {
        const int o = 3 * R + h * 12;
        S.pH.push_back(x(Slice(o, o + 3)));
        S.RH.push_back(SX::reshape(x(Slice(o + 3, o + 12)), 3, 3));   // column-major, like MATLAB
    }
    const int po = G.poIdx();
    S.po = x(Slice(po, po + 3));
    S.Ro = SX::reshape(x(Slice(po + 3, po + 12)), 3, 3);
    return S;
}

// The 6 inputs of hand h: [linear velocity; spatial angular velocity] (hand_u).
static SX handU(const SX& u, int h, const CoopNMPCParams& P)
{
    const int start = G.rob[h] * 15 + 3 + 6 * G.side[h];
    return u(Slice(start, start + 6));
}

// The base inputs (vx, vy, wz) of robot i.
static SX baseU(const SX& u, int i)
{
    return u(Slice(i * 15, i * 15 + 3));
}

// Pelvis position (x, y, zbar) and yaw rotation of robot i (pelvis in build_g1_nmpc.m).
static void pelvis(const SX& b, double zbar, SX& pB, SX& RB)
{
    pB = SX::vertcat({b(0), b(1), zbar});
    RB = Rz(b(2));
}

// Grasp orientation Q{h} as a constant matrix.
static SX graspQ(const CoopNMPCParams& P, int h)
{
    return Rz(SX(G.Qyaw[h]));
}

static SX vec3(const double v[3])
{
    return SX::vertcat({v[0], v[1], v[2]});
}

int main(int argc, char** argv)
{
    CoopNMPCParams P = defaultCoopNMPCParams();
    std::string baseName = "g1_coop_nmpc";
    int K = COOP_NOBS_SLOTS;
    int gridX = 0, gridY = 0;          // 0: the params' 4 pieces
    std::string dropList;
    int cbfNodes = -1;
    bool qpFilter = false;
    bool qpOnly = false;               // --qp-only: write only NAME_qp.so (the baseline's filter, full barriers)
    double dwzMax = 0.0;               // --dwz-max: |turn-rate change| per step for each robot [rad/s] (0 = off)
    int nRobots = 2;                   // --robots: team size (coop_geom_n.hpp); 2 = the deployed solver
    for (int a = 1; a < argc; a++) {
        const std::string arg = argv[a];
        auto next = [&]() -> std::string {
            if (a + 1 >= argc) { std::cerr << arg << " needs a value" << std::endl; exit(1); }
            return argv[++a];
        };
        if (arg == "--name") baseName = next();
        else if (arg == "--N") P.N = std::stoi(next());
        else if (arg == "--slots") K = std::stoi(next());
        else if (arg == "--spheres") {
            const std::string v = next();
            const size_t xpos = v.find('x');
            gridX = std::stoi(v.substr(0, xpos));
            gridY = std::stoi(v.substr(xpos + 1));
        }
        else if (arg == "--drop") dropList = "," + next() + ",";
        else if (arg == "--cbf-nodes") cbfNodes = std::stoi(next());
        else if (arg == "--palm-deg") P.palmMaxDeg = std::stod(next());
        else if (arg == "--dwz-max") dwzMax = std::stod(next());
        else if (arg == "--robots") nRobots = std::stoi(next());
        else if (arg == "--qp-filter") qpFilter = true;
        else if (arg == "--qp-only") { qpFilter = true; qpOnly = true; }
        else { std::cerr << "unknown option " << arg << std::endl; exit(1); }
    }
    if (nRobots != 2 && nRobots != 3) { std::cerr << "--robots 2 or 3" << std::endl; exit(1); }
    G = makeCoopGeom(nRobots, P);
    if (nRobots != 2 && baseName == "g1_coop_nmpc") baseName = "g1_coop" + std::to_string(nRobots) + "_nmpc";
    if (G.rhom > 0) { P.rhom = G.rhom; P.rhomV = G.rhomV; }
    const int R = G.R, NH = G.NH;
    auto dropped = [&](const std::string& t) {
        return dropList.find(",all,") != std::string::npos || dropList.find("," + t + ",") != std::string::npos;
    };
    const bool useI = !dropped("I"), useII = !dropped("II"), useIII = !dropped("III"), useIV = !dropped("IV");
    const bool useVo = P.useBaseCbf && !dropped("Vo"), useVb = P.useBaseCbf && !dropped("Vb");
    if (dropped("VI")) P.palmMaxDeg = 0.0;

    // Payload pieces (Type II): the params' 4, or a grid. Grid cell c of a gx x gy grid over the box top
    // (half sizes box[0], box[1]): centre at the cell centre, CARRY_BOX_DZ high; horizontal radius A such
    // that the cell's top corner (dx, dy, box[2]) is on the ellipsoid of height rhomV:
    // (dx^2 + dy^2) / A^2 + box[2]^2 / rhomV^2 = 1.
    std::vector<std::vector<double>> pieces;
    if (!G.pieces.empty()) {
        pieces = G.pieces;                 // the team geometry's own pieces (R = 3: the triangular board)
    } else if (gridX <= 0) {
        for (int m = 0; m < COOP_NPAYSPH; m++) pieces.push_back({P.a[m][0], P.a[m][1], P.a[m][2]});
    } else {
        const double cx = P.box[0] / gridX, cy = P.box[1] / gridY;   // half sizes of a cell
        const double dz2 = (P.box[2] * P.box[2]) / (P.rhomV * P.rhomV);
        P.rhom = std::sqrt((cx * cx + cy * cy) / (1.0 - dz2));
        for (int i = 0; i < gridX; i++)
            for (int j = 0; j < gridY; j++)
                pieces.push_back({-P.box[0] + (2 * i + 1) * cx, -P.box[1] + (2 * j + 1) * cy, CARRY_BOX_DZ});
    }
    std::cout << "options: robots " << R << ", name " << baseName << ", N " << P.N << ", slots " << K << ", payload pieces "
              << pieces.size() << " (rhom " << P.rhom << "), drop '" << dropList << "', cbf nodes "
              << (cbfNodes < 0 ? P.N : cbfNodes) << ", palm " << P.palmMaxDeg << " deg, dwz max " << dwzMax
              << (qpFilter ? ", qp filter" : "") << std::endl;

    const int nx = G.nx();
    const int nu = G.nu();
    const int N = P.N;
    if (cbfNodes < 0) cbfNodes = N;
    const double Ts = P.Ts;

    SX x = SX::sym("x", nx);
    SX u = SX::sym("u", nu);
    SX grasp = SX::sym("grasp", 3 * NH);   // r_h of the 4 hands, payload frame (only for Gres, the monitor)
    StateParts S = unpack(x);
    std::vector<SX> rH(NH), aH(NH);
    for (int h = 0; h < NH; h++) {
        rH[h] = grasp(Slice(3 * h, 3 * h + 3));
        aH[h] = S.pH[h] - S.po;              // lever arm payload -> hand h (= R_o r_h on the grasp)
    }
    SX uo = u(Slice(15 * R, 15 * R + 6));
    SX vo = uo(Slice(0, 3));
    SX wo = uo(Slice(3, 6));

    // ------------------------------------------------ 1) Constraint-consistent discrete-time model (29-33)
    std::vector<SX> xnParts;
    for (int i = 0; i < R; i++) {
        SX uB = baseU(u, i);
        SX Bi = Rz(S.b[i](2));
        xnParts.push_back(S.b[i] + Ts * mtimes(Bi, uB));                       // (29)
    }
    SX Ek, Gk;
    so3Exp(Ts * wo, Ek, Gk);           // Ek = exp(Ts*wo^), Gk = Ek - I - Ts*wo^
    SX pon = S.po + Ts * vo;                                                    // (30)
    SX Ron = mtimes(Ek, S.Ro);                                                  // (31)
    for (int h = 0; h < NH; h++) {
        SX uh = handU(u, h, P);
        SX Eh, Gh;
        so3Exp(Ts * uh(Slice(3, 6)), Eh, Gh);
        SX pn = S.pH[h] + Ts * uh(Slice(0, 3)) + mtimes(Gk, aH[h]);   // (33), R_o r_h = a_h
        SX Rn = mtimes(Eh, S.RH[h]);                                                       // (32)
        xnParts.push_back(pn);
        xnParts.push_back(SX::reshape(Rn, 9, 1));
    }
    xnParts.push_back(pon);
    xnParts.push_back(SX::reshape(Ron, 9, 1));
    SX xn = SX::vertcat(xnParts);
    Function Fd("Fd", {x, u}, {xn});

    // ------------------------------------------------ 2) Grasp velocity equalities S*u_i = A_i(q_o)*u_o (9-10)
    std::vector<SX> geqParts;
    for (int h = 0; h < NH; h++) {
        SX uh = handU(u, h, P);
        SX Ar = aH[h];                       // R_o r_h = a_h
        geqParts.push_back(uh(Slice(0, 3)) - (vo - mtimes(hat(Ar), wo)));
        geqParts.push_back(uh(Slice(3, 6)) - wo);
    }
    SX geq = SX::vertcat(geqParts);
    Function Geq("Geq", {x, u}, {geq});

    // ------------------------------------------------ 3) Node-level grasp residual (monitored, not imposed)
    std::vector<SX> gresParts;
    for (int h = 0; h < NH; h++) {
        SX Re = mtimes(mtimes(S.Ro, graspQ(P, h)).T(), S.RH[h]);
        gresParts.push_back(S.pH[h] - S.po - mtimes(S.Ro, rH[h]));
        gresParts.push_back(0.5 * vee(Re - Re.T()));
    }
    Function Gres("Gres", {x, grasp}, {SX::vertcat(gresParts)});

    // ------------------------------------------------ 4) Hand commands in the WBC (pelvis) frame (6)
    std::vector<SX> cmdParts;
    for (int h = 0; h < NH; h++) {
        const int i = G.rob[h];
        SX uB = baseU(u, i);
        SX uh = handU(u, h, P);
        SX pB, RB;
        pelvis(S.b[i], G.zbar[i], pB, RB);
        SX pBdot = mtimes(RB, SX::vertcat({uB(0), uB(1), 0}));
        SX wB = SX::vertcat({0, 0, uB(2)});
        SX xidot = mtimes(RB.T(), uh(Slice(0, 3)) - pBdot - mtimes(hat(wB), S.pH[h] - pB));
        SX wrel = mtimes(RB.T(), uh(Slice(3, 6)) - wB);
        cmdParts.push_back(xidot);
        cmdParts.push_back(wrel);
    }
    SX cmd = SX::vertcat(cmdParts);
    Function Cmd("Cmd", {x, u}, {cmd});

    // ------------------------------------------------ 5) Barrier functions h(q), classes I..V
    // The obstacles are parameters: K = COOP_NOBS_SLOTS slots of (x, y, z, radius, active).
    // A slot that is off (active = 0) gives h = 1 at every node, so its CBF row
    // (1 - beta) h_k - h_{k+1} = -beta <= 0 always holds and does nothing.
    SX obsPar = SX::sym("obs", COOP_NOBS_PAR * K);
    std::vector<SX> oPos(K), oRad(K), oAct(K);
    for (int l = 0; l < K; l++) {
        const int o = COOP_NOBS_PAR * l;
        oPos[l] = obsPar(Slice(o, o + 3));
        oRad[l] = obsPar(o + 3);
        oAct[l] = obsPar(o + 4);
    }
    // h for an obstacle slot: act * (d'd - rad^2) + (1 - act) * 1
    auto slotBarrier = [](const SX& d, const SX& rad, const SX& act) {
        return act * (mtimes(d.T(), d) - rad * rad) + (1 - act);
    };
    std::vector<SX> hv;
    std::vector<double> beta;
    std::vector<double> cls;
    // Type I: hand-torso
    for (int h = 0; h < NH && useI; h++) {
        const int i = G.rob[h];
        SX pB, RB;
        pelvis(S.b[i], G.zbar[i], pB, RB);
        SX d = S.pH[h] - (pB + mtimes(RB, vec3(P.torsoOff)));
        const double rad = P.rhoH + P.rhoT + P.delI;
        hv.push_back(mtimes(d.T(), d) - rad * rad);
        beta.push_back(P.beta[0]); cls.push_back(1);
    }
    // Type II: payload-obstacle. Each payload piece is an ellipsoid, rhom wide and rhomV tall
    // (rhomV = rhom: the advisor's sphere). With A = rhom + r_l + delII, B = rhomV + r_l + delII:
    //   h = dx^2 + dy^2 + (A/B)^2 dz^2 - A^2   (= d'd - A^2 when A = B, exactly g1_params.m)
    for (int l = 0; l < K && useII; l++) {
        for (size_t m = 0; m < pieces.size(); m++) {
            SX d = S.po + mtimes(S.Ro, SX::vertcat({pieces[m][0], pieces[m][1], pieces[m][2]})) - oPos[l];
            SX A = P.rhom + oRad[l] + P.delII;
            SX Bv = P.rhomV + oRad[l] + P.delII;
            SX k2 = (A / Bv) * (A / Bv);
            SX hII = d(0) * d(0) + d(1) * d(1) + k2 * d(2) * d(2) - A * A;
            hv.push_back(oAct[l] * hII + (1 - oAct[l]));
            beta.push_back(P.beta[1]); cls.push_back(2);
        }
    }
    // Type III: hand-obstacle
    for (int h = 0; h < NH && useIII; h++) {
        for (int l = 0; l < K; l++) {
            SX d = S.pH[h] - oPos[l];
            hv.push_back(slotBarrier(d, P.rhoH + oRad[l] + P.delIII, oAct[l]));
            beta.push_back(P.beta[2]); cls.push_back(3);
        }
    }
    // Type IV: hand workspace ellipsoid (pelvis frame)
    SX Pws = SX::zeros(3, 3);
    for (int k = 0; k < 3; k++) Pws(k, k) = 1.0 / (P.wsAxes[k] * P.wsAxes[k]);
    for (int h = 0; h < NH && useIV; h++) {
        const int i = G.rob[h];
        SX pB, RB;
        pelvis(S.b[i], G.zbar[i], pB, RB);
        SX e = mtimes(RB.T(), S.pH[h] - pB) - vec3(G.xibar[h].data());
        hv.push_back(1 - mtimes(mtimes(e.T(), Pws), e));
        beta.push_back(P.beta[3]); cls.push_back(4);
    }
    // Type V (extra): base-obstacle (vertical cylinders) and base-base
    if (useVo) {
        for (int i = 0; i < R; i++) {
            for (int l = 0; l < K; l++) {
                SX d = S.b[i](Slice(0, 2)) - oPos[l](Slice(0, 2));
                hv.push_back(slotBarrier(d, P.rhoB + oRad[l] + P.delV, oAct[l]));
                beta.push_back(P.beta[4]); cls.push_back(5);
            }
        }
    }
    if (useVb) {   // every pair of robots (R = 2: the one pair of build_g1_nmpc.m)
        for (int i = 0; i < R; i++) {
            for (int j = i + 1; j < R; j++) {
                SX d = S.b[i](Slice(0, 2)) - S.b[j](Slice(0, 2));
                const double rad = 2 * P.rhoB + P.delV;
                hv.push_back(mtimes(d.T(), d) - rad * rad);
                beta.push_back(P.beta[4]); cls.push_back(5);
            }
        }
    }
    if (hv.empty()) {   // every barrier type dropped: one constant h = 1 keeps Hf's shape valid (its row is -beta <= 0)
        hv.push_back(SX(1.0));
        beta.push_back(0.3); cls.push_back(0);
    }
    SX hvec = SX::vertcat(hv);
    Function Hf("Hf", {x, obsPar}, {hvec});
    const int nh = static_cast<int>(beta.size());

    // Palm orientation: h_h = tr(R_B^T R_H) - 1 - 2 cos(palmMaxDeg) >= 0 <=> palm h within palmMaxDeg of the carry pose
    // (R_B^T R_H = identity there; the commanded palm is R_B^T R_H times the constant palm tilt, the same angle).
    std::vector<SX> hpParts;
    for (int h = 0; h < NH; h++) {
        SX pB, RB;
        pelvis(S.b[G.rob[h]], G.zbar[G.rob[h]], pB, RB);
        SX Rrel = mtimes(RB.T(), S.RH[h]);
        hpParts.push_back(Rrel(0, 0) + Rrel(1, 1) + Rrel(2, 2) - 1 - 2 * std::cos(P.palmMaxDeg * M_PI / 180.0));
    }
    Function Hp("Hp", {x}, {SX::vertcat(hpParts)});

    // ------------------------------------------------ 6) Stage and terminal costs (25-26, 36)
    SX ref = SX::sym("ref", COOP_NREF);    // [po_d(3); vec(Ro_d)(9); uo_d(6)]
    SX pod = ref(Slice(0, 3));
    SX Rod = SX::reshape(ref(Slice(3, 12)), 3, 3);
    SX uod = ref(Slice(12, 18));
    SX Re = mtimes(Rod.T(), S.Ro);
    SX eo = SX::vertcat({S.po - pod, 0.5 * vee(Re - Re.T())});   // smooth Log approximation
    SX lx = 0;
    if (P.rotErrTrace) {
        // Position as before; orientation by the angle: Qo_rot (3 - tr Re) = Qo_rot 2 (1 - cos theta), which grows
        // all the way to 180 deg (the vee form is sin^2 theta: zero again at 180 deg). See coop_nmpc_params.hpp.
        if (P.Qo[3] != P.Qo[4] || P.Qo[3] != P.Qo[5]) {
            std::cerr << "rotErrTrace needs equal rotation weights Qo[3..5]" << std::endl;
            exit(1);
        }
        for (int k = 0; k < 3; k++) lx += P.Qo[k] * eo(k) * eo(k);
        lx += P.Qo[3] * (3 - (Re(0, 0) + Re(1, 1) + Re(2, 2)));
    } else {
        for (int k = 0; k < 6; k++) lx += P.Qo[k] * eo(k) * eo(k);
    }
    SX du_o = uo - uod;
    SX lu = P.Wo * mtimes(du_o.T(), du_o);
    for (int h = 0; h < NH; h++) {
        const int i = G.rob[h];
        SX pB, RB;
        pelvis(S.b[i], G.zbar[i], pB, RB);
        SX Rrel = mtimes(RB.T(), S.RH[h]);                     // Rbar{h} = eye(3)
        SX eh = SX::vertcat({mtimes(RB.T(), S.pH[h] - pB) - vec3(G.xibar[h].data()), 0.5 * vee(Rrel - Rrel.T())});
        for (int k = 0; k < 6; k++) lx += P.Qh[k] * eh(k) * eh(k);
    }
    for (int i = 0; i < R; i++) {
        SX ui = u(Slice(i * 15, i * 15 + 15));
        for (int k = 0; k < 3; k++) lu += P.WB[k] * ui(k) * ui(k);              // blkdiag(WB, WH, WH)
        for (int k = 3; k < 15; k++) lu += P.WH * ui(k) * ui(k);
    }
    Function Lx("Lx", {x, ref}, {lx});
    Function Lu("Lu", {x, u, ref}, {lu});

    // ------------------------------------------------ 7) NLP (36-37), multiple shooting
    // Decision vector z = [vec(X); vec(U)], X is 66 x (N+1), U is 36 x N (same order as Opti).
    // Parameter vector p = [x0 (66); uprev (36); vec(REF) (18 x (N+1)); obstacle slots (5 K)].
    SX X = SX::sym("X", nx, N + 1);
    SX U = SX::sym("U", nu, N);
    SX x0 = SX::sym("x0", nx);
    SX uprev = SX::sym("uprev", nu);
    SX REF = SX::sym("REF", COOP_NREF, N + 1);
    SX OBS = SX::sym("OBS", COOP_NOBS_PAR * K);   // the same obstacles at every node (they do not move)

    // Weights on input changes: [base 3, hands 12] per robot, then payload 6.
    std::vector<double> wdu;
    for (int i = 0; i < R; i++) {
        for (int k = 0; k < 3; k++) wdu.push_back(P.wduBase);
        for (int k = 0; k < 12; k++) wdu.push_back(P.wduHand);
    }
    for (int k = 0; k < 6; k++) wdu.push_back(P.wduPayload);

    // Box-bounded inputs: base 1 (0:3), base 2 (15:18), payload (30:36).
    std::vector<int> idxB;                 // R = 2: {0, 1, 2, 15, 16, 17, 30, ..., 35}
    std::vector<double> lbB, ubB;
    for (int i = 0; i < R; i++)
        for (int k = 0; k < 3; k++) { idxB.push_back(15 * i + k); lbB.push_back(P.uB_lb[k]); ubB.push_back(P.uB_ub[k]); }
    for (int k = 0; k < 6; k++) { idxB.push_back(15 * R + k); lbB.push_back(-P.uo_max[k]); ubB.push_back(P.uo_max[k]); }

    const double inf = std::numeric_limits<double>::infinity();
    SX J = 0;
    std::vector<SX> g;
    std::vector<double> lbg, ubg;

    // X(:,1) == x0
    g.push_back(X(Slice(), 0) - x0);
    for (int k = 0; k < nx; k++) { lbg.push_back(0); ubg.push_back(0); }

    for (int k = 0; k < N; k++) {
        SX xk = X(Slice(), k);
        SX uk = U(Slice(), k);
        SX du = (k == 0) ? SX(uk - uprev) : SX(uk - U(Slice(), k - 1));
        SX duCost = 0;
        for (int j = 0; j < nu; j++) duCost += wdu[j] * du(j) * du(j);
        SX refk = REF(Slice(), k);
        J += Ts * (Lx(std::vector<SX>{xk, refk})[0] + Lu(std::vector<SX>{xk, uk, refk})[0] + duCost);

        // model (grasp-consistent)
        g.push_back(X(Slice(), k + 1) - Fd(std::vector<SX>{xk, uk})[0]);
        for (int j = 0; j < nx; j++) { lbg.push_back(0); ubg.push_back(0); }
        // S u_i = A_i(q_o) u_o
        g.push_back(Geq(std::vector<SX>{xk, uk})[0]);
        for (int j = 0; j < 6 * NH; j++) { lbg.push_back(0); ubg.push_back(0); }
        // turn-rate change limit (ablation --dwz-max): wz of every robot (u[15 i + 2])
        if (dwzMax > 0.0) {
            std::vector<SX> dwz;
            for (int i = 0; i < R; i++) dwz.push_back(du(15 * i + 2));
            g.push_back(SX::vertcat(dwz));
            for (int j = 0; j < R; j++) { lbg.push_back(-dwzMax); ubg.push_back(dwzMax); }
        }
        // U_i (base), U_o
        std::vector<SX> ub;
        for (int j : idxB) ub.push_back(uk(j));
        g.push_back(SX::vertcat(ub));
        for (size_t j = 0; j < idxB.size(); j++) { lbg.push_back(lbB[j]); ubg.push_back(ubB[j]); }
        // U_i (hands, WBC frame)
        g.push_back(Cmd(std::vector<SX>{xk, uk})[0]);
        for (int h = 0; h < NH; h++) {
            for (int j = 0; j < 6; j++) { lbg.push_back(-P.cmd_max[j]); ubg.push_back(P.cmd_max[j]); }
        }
        // discrete CBF: h(x_{k+1}) >= (1 - beta) .* h(x_k), written as (1 - beta) .* h(x_k) - h(x_{k+1}) <= 0
        // (ablation --cbf-nodes: only for the first cbfNodes steps)
        if (k < cbfNodes) {
        SX hk = Hf(std::vector<SX>{xk, OBS})[0];
        SX hk1 = Hf(std::vector<SX>{X(Slice(), k + 1), OBS})[0];
        SX cbf = SX::zeros(nh, 1);
        for (int j = 0; j < nh; j++) cbf(j) = (1 - beta[j]) * hk(j) - hk1(j);
        g.push_back(cbf);
        for (int j = 0; j < nh; j++) { lbg.push_back(-inf); ubg.push_back(0); }
        // Palm orientation limit (coop_nmpc_params.hpp palmMaxDeg): each palm within palmMaxDeg of the carry pose,
        // relative to its robot's heading, as h(x_{k+1}) >= (1 - betaPalm) h(x_k).
        if (P.palmMaxDeg > 0.0) {
            g.push_back(Hp(std::vector<SX>{xk})[0] * (1 - P.betaPalm) - Hp(std::vector<SX>{X(Slice(), k + 1)})[0]);
            for (int h = 0; h < NH; h++) { lbg.push_back(-inf); ubg.push_back(0); }
        }
        }   // k < cbfNodes
    }
    J += P.wT * Lx(std::vector<SX>{X(Slice(), N), REF(Slice(), N)})[0];

    SX z = SX::vertcat({SX::reshape(X, nx * (N + 1), 1), SX::reshape(U, nu * N, 1)});
    SX p = SX::vertcat({x0, uprev, SX::reshape(REF, COOP_NREF * (N + 1), 1), OBS});
    SX gAll = SX::vertcat(g);
    SXDict nlp = {{"x", z}, {"f", J}, {"g", gAll}, {"p", p}};

    std::cout << "NLP: " << z.size1() << " variables, " << gAll.size1() << " constraints, "
              << nh << " barriers per node, " << p.size1() << " parameters" << std::endl;

    Dict opts;
    opts["print_time"] = false;
    opts["ipopt.print_level"] = 0;
    opts["ipopt.sb"] = "yes";
    Function solver = nlpsol("solver", "ipopt", nlp, opts);

    // ------------------------------------------------ code generation
    // 1. NLP functions for IPOPT (cost, constraints, gradient, Jacobian, Hessian).
    const std::string nlpName = baseName + "_nlp";
    if (!qpOnly) solver.generate_dependencies(nlpName + ".c");

    // 2. Model functions used by the controller outside the solver, and the NLP bounds.
    Function nlpBounds("nlp_bounds", std::vector<SX>{}, {SX(DM(lbg)), SX(DM(ubg))},
                       std::vector<std::string>{}, {"lbg", "ubg"});
    Function barrierClass("barrier_class", std::vector<SX>{}, {SX(DM(cls))},
                          std::vector<std::string>{}, {"cls"});
    const std::string funcName = baseName + "_funcs";
    Dict cgOpts;
    cgOpts["with_header"] = false;
    CodeGenerator cg(funcName + ".c", cgOpts);
    cg.add(Fd);
    cg.add(Hf);
    cg.add(Gres);
    cg.add(Cmd);
    cg.add(Geq);
    cg.add(nlpBounds);
    cg.add(barrierClass);
    if (!qpOnly) cg.generate();

    // 2b. Ablation baseline: a one-step (zero-horizon) CBF-QP safety filter. For the measured x and a nominal
    //     input un (the first input of an NMPC without barriers), the QP over du = u - un:
    //       min du' du   s.t.  glb - g(x, un) <= A du <= gub - g(x, un),   A = dg/du at un
    //     with g = [grasp equalities Geq; base and payload input bounds; pelvis-frame hand commands Cmd;
    //               every barrier: (1 - beta) h(x) - h(Fd(x, u)) <= 0; palm: same with betaPalm].
    //     Geq, the bounds and Cmd are affine in u (exact); only the barriers are linearized at un.
    std::vector<std::string> names;
    if (!qpOnly) names = {nlpName, funcName};
    if (qpFilter) {
        SX unom = SX::sym("un", nu);
        SX xs = SX::sym("xs", nx);
        SX us = SX::sym("us", nu);
        std::vector<SX> gq;
        std::vector<double> qlb, qub;
        gq.push_back(Geq(std::vector<SX>{xs, us})[0]);
        for (int j = 0; j < 6 * NH; j++) { qlb.push_back(0); qub.push_back(0); }
        std::vector<SX> ubx;
        for (int j : idxB) ubx.push_back(us(j));
        gq.push_back(SX::vertcat(ubx));
        for (size_t j = 0; j < idxB.size(); j++) { qlb.push_back(lbB[j]); qub.push_back(ubB[j]); }
        gq.push_back(Cmd(std::vector<SX>{xs, us})[0]);
        for (int h = 0; h < NH; h++) for (int j = 0; j < 6; j++) { qlb.push_back(-P.cmd_max[j]); qub.push_back(P.cmd_max[j]); }
        SX xn1 = Fd(std::vector<SX>{xs, us})[0];
        SX h0 = Hf(std::vector<SX>{xs, obsPar})[0];
        SX h1 = Hf(std::vector<SX>{xn1, obsPar})[0];
        SX cq = SX::zeros(nh, 1);
        for (int j = 0; j < nh; j++) cq(j) = (1 - beta[j]) * h0(j) - h1(j);
        gq.push_back(cq);
        for (int j = 0; j < nh; j++) { qlb.push_back(-inf); qub.push_back(0); }
        if (P.palmMaxDeg > 0.0) {
            gq.push_back(Hp(std::vector<SX>{xs})[0] * (1 - P.betaPalm) - Hp(std::vector<SX>{xn1})[0]);
            for (int h = 0; h < NH; h++) { qlb.push_back(-inf); qub.push_back(0); }
        }
        SX gqv = SX::vertcat(gq);
        SX Aq = SX::jacobian(gqv, us);
        Function gfun("gq", {xs, us, obsPar}, {gqv, Aq});
        SX gn = gfun(std::vector<SX>{xs, unom, obsPar})[0];
        SX An = gfun(std::vector<SX>{xs, unom, obsPar})[1];
        // lba = glb - g(x, un), uba = gub - g(x, un) (+-inf stays +-inf)
        Function qpData("qp_data", {xs, unom, obsPar}, {densify(An), gn},
                        {"x", "un", "obs"}, {"A", "g"});
        Function qpBounds("qp_bounds", std::vector<SX>{}, {SX(DM(qlb)), SX(DM(qub))},
                          std::vector<std::string>{}, {"lbg", "ubg"});
        const std::string qpName = baseName + "_qp";
        CodeGenerator cq2(qpName + ".c", cgOpts);
        cq2.add(qpData);
        cq2.add(qpBounds);
        cq2.generate();
        names.push_back(qpName);
        std::cout << "QP filter: " << nu << " variables, " << qlb.size() << " constraints" << std::endl;
    }

    // 3. Compile into shared libraries (-O3, position independent).
    for (const std::string& name : names) {
        const std::string command = "gcc -fPIC -shared -O3 " + name + ".c -o " + name + ".so -lm";
        std::cout << command << std::endl;
        const auto t0 = std::chrono::steady_clock::now();
        if (std::system(command.c_str()) != 0) {
            std::cerr << "Compilation of " << name << ".c failed" << std::endl;
            exit(1);
        }
        const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::cout << "  compiled in " << sec << " s" << std::endl;
    }
    std::cout << "Wrote " << nlpName << ".so and " << funcName << ".so" << std::endl;
    return 0;
}
