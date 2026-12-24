#ifndef COOP_GEOM_N_HPP
#define COOP_GEOM_N_HPP

// Team geometry for the N-robot cooperative NMPC (3-robot milestone, branch ablations_ral).
// R robots, NH = 2R hands; hand h belongs to robot h / 2, side h % 2 (0 left, 1 right).
// State  x (27 R + 12): [b_0 .. b_{R-1} (3 each); hand h: p (3), vec(R) (9); payload p (3), vec(R) (9)]
// Input  u (15 R + 6):  [robot i: uB (3), uL (6), uR (6); payload twist (6)]
// R = 2 reproduces coop_nmpc_params.hpp exactly (the deployed two-robot solver); R = 3 is a triangular board.

#include <array>
#include <cmath>
#include <vector>

#include "coop_nmpc_params.hpp"

struct CoopGeom
{
    int R = 2, NH = 4;
    std::vector<int> rob, side;                    // per hand
    std::vector<std::array<double, 3>> r;          // grasp point, payload frame, per hand
    std::vector<double> Qyaw;                      // grasp orientation Rz(Qyaw), per hand
    std::vector<std::array<double, 3>> xibar;      // preferred pelvis-relative hand position, per hand
    std::vector<double> zbar;                      // pelvis height, per robot
    std::vector<std::array<double, 3>> b0;         // initial base pose (x, y, psi), per robot
    std::vector<std::vector<double>> pieces;       // payload collision pieces (payload frame), empty = the params' 4
    double rhom = 0.0, rhomV = 0.0;                // their horizontal / vertical size (0 = the params')
    int nx() const { return 27 * R + 12; }
    int nu() const { return 15 * R + 6; }
    int poIdx() const { return 27 * R; }           // payload position in x (rotation at poIdx() + 3)
};

// R = 2: the deployed geometry (coop_nmpc_params.hpp). R = 3: an equilateral board, one robot at the midpoint of
// each edge facing the centre, in the same carry pose as the two-robot team (pelvis 0.53 m from the centre, palms
// 0.25 m from the centre and 0.26 m apart). Robot i faces direction alpha_i = 2 pi i / 3 and stands at
// -0.53 (cos alpha_i, sin alpha_i): robot 0 is where robot A is in the two-robot team (x = -0.53, facing +x), and with
// R = 2 this rule gives exactly the deployed grasp points. Board: inradius 0.36 m (edge 1.25 m: in the sim the robots
// stand a few cm further out and the policy reaches ~0.24 m, so the palms end ~5 cm inside each edge), 4 cm thick, its
// centre 8.5 cm above the palm plane (the 45 deg palms' contact surfaces are ~6 cm above the palm points); 4 payload pieces (centre + 0.36 m toward each vertex), 0.38 m wide, 0.10 m tall (they cover
// the whole board, vertices included). The grasp points used at run time are measured (the coordinator).
inline CoopGeom makeCoopGeom(int R, const CoopNMPCParams& P)
{
    CoopGeom G;
    G.R = R;
    G.NH = 2 * R;
    if (R == 2) {
        for (int h = 0; h < 4; h++) {
            G.rob.push_back(P.rob[h]);
            G.side.push_back(P.side[h]);
            G.r.push_back({P.r[h][0], P.r[h][1], P.r[h][2]});
            G.Qyaw.push_back(P.Qyaw[h]);
            G.xibar.push_back({P.xibar[h][0], P.xibar[h][1], P.xibar[h][2]});
        }
        G.zbar = {P.zbar[0], P.zbar[1]};
        G.b0 = {{P.b1_0[0], P.b1_0[1], P.b1_0[2]}, {P.b2_0[0], P.b2_0[1], P.b2_0[2]}};
        return G;
    }
    const double d = 0.53, rin = 0.25, half = 0.13;
    for (int i = 0; i < R; i++) {
        const double a = 2.0 * M_PI * i / R;                 // robot i faces direction a (robot 0: +x)
        const double c = std::cos(a), s = std::sin(a);
        G.zbar.push_back(P.zbar[0]);
        G.b0.push_back({-d * c, -d * s, a});
        for (int sd = 0; sd < 2; sd++) {
            const double off = (sd == 0) ? half : -half;     // left hand on the robot's left
            G.rob.push_back(i);
            G.side.push_back(sd);
            G.r.push_back({-rin * c - off * s, -rin * s + off * c, 0.0});
            G.Qyaw.push_back(a);
            G.xibar.push_back({P.xibar[sd][0], P.xibar[sd][1], P.xibar[sd][2]});
        }
    }
    const double dz = 0.085, boardRin = 0.36;                 // the board is larger than the grasp circle: the
    G.pieces.push_back({0.0, 0.0, dz});                      // palms sit ~5 cm inside each edge
    for (int i = 0; i < R; i++) {                            // toward the vertex opposite robot i's edge
        const double a = 2.0 * M_PI * i / R;
        G.pieces.push_back({boardRin * std::cos(a), boardRin * std::sin(a), dz});
    }
    G.rhom = 0.38;
    G.rhomV = 0.10;
    return G;
}

#endif
