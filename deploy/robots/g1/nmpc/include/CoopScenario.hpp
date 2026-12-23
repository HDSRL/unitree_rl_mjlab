#ifndef COOP_SCENARIO_HPP
#define COOP_SCENARIO_HPP

// A scenario for the cooperative NMPC: obstacles, payload reference and run length, read from
// a YAML file in nmpc/scenarios/ (format: see advisor.yaml).
//
// Reference: the payload starts at po0, level, yaw 0, and visits the waypoints in order. Each
// segment uses the advisor's profile (main_g1_coop_nmpc.m): straight line, quintic time scaling
// s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5, angle ramps with the same timing, exact derivative as
// feedforward. It stops (zero velocity) at every waypoint. Orientation: R = Rz(yaw) Ry(pitch)
// Rx(roll) with each angle ramped; yaw-only waypoints give exactly the advisor's Rz(s yaw_f).
//
// Obstacles: any number. The NLP has COOP_NOBS_SLOTS slots; updateSlots() puts the obstacles
// nearest to the payload in them. An obstacle keeps its slot while it stays among the nearest,
// so the warm-start multipliers of the previous solve still belong to the same obstacle.
//
// Bars (scenario key bars): horizontal cylinders hung from above. The NLP only knows spheres, so each
// bar becomes `spheres` spheres along its axis (option A of 2026-12-16: no solver change): spacing
// s = length / spheres, centres at the middle of each piece, radius sqrt(r^2 + (s/2)^2), so that the
// spheres cover the whole cylinder (their ends reach (s/2 + that radius) past the bar's ends). Each
// sphere is an ordinary obstacle: payload (II), hands (III) and bases (V: a vertical cylinder from the
// floor up, so keep a bar between the robots). The spheres follow obs_'s posts: obs_ = posts, then the
// spheres of bar 0, bar 1, ...

#include <Eigen/Dense>
#include <string>
#include <vector>

#include "coop_nmpc_params.hpp"

class CoopScenario
{
public:
    // A bar in the scenario frame: centre x, y, axis height z [m], yaw [rad] of the direction from the
    // centre to the bar's MARKER END (the end its Motive markers are on), pitch [rad] of that direction
    // (+ = the marker end higher: a slanted bar), length, radius [m], spheres, and the Motive body that
    // tracks it (mocap: k = Obstacle_k, 1-based; 0 = none).
    struct Bar { double x, y, z, yaw, pitch, length, radius; int spheres; int mocap; };
private:
    std::vector<Bar> barsScen_;        // as in the file
    std::vector<Eigen::Vector3d> barC_, barA_;        // world: centre and unit axis (toward the marker end)
    std::vector<Eigen::Vector3d> barCExp_, barAExp_;  // world, where the scenario expects them (setStart)
    void rebuildBarSpheres(int i);     // write bar i's spheres into obs_
    std::string name_;
    double tsim_;
    // Waypoints: x, y, z, roll, pitch, yaw [rad], in the world; wp_[0] is the start (setStart).
    // The file gives them (and the obstacles) in the SCENARIO frame: x, y and yaw relative to the
    // payload's pose when the run starts (x from robot A to robot B), heights above the floor.
    std::vector<std::vector<double>> wp_;
    std::vector<std::vector<double>> wpScen_;   // as in the file (scenario frame), without the start
    std::vector<std::vector<double>> obsScen_;  // as in the file
    std::vector<double> segT_;         // duration of the segment that ends at wp_[i + 1] [s]
    std::vector<double> segStart_;     // start time of each segment [s]
    // Optional closed-loop trajectory after the waypoints (scenario key trajectory, see reference()): an ellipse through
    // the scenario origin, centre at (-rx, 0) in the scenario frame, x semi-axis rx, y semi-axis ry, counter-clockwise,
    // one lap per period with a quintic time scaling over all laps (starts and ends at rest); heading tangent (the box
    // turns with the path: +360 deg per lap) or fixed. Height: the last waypoint's.
    bool trajOn_ = false;
    double trajRx_ = 0.0, trajRy_ = 0.0, trajPeriod_ = 0.0;
    int trajLaps_ = 1;
    bool trajTangent_ = false;
    bool trajEight_ = false;      // type eight: a figure 8 (lemniscate of Gerono) 2 rx wide (scenario x) by 2 ry long
                                  // on scenario +y (robot A's left), starting at the tip of one lobe, the path along
                                  // -x (toward robot A);
                                  // heading tangent swings +-(180 - atan2(ry, 2 rx)) deg and back to 0 (one lobe left, one right)
    bool trajStartEnd_ = false;   // start at an END of the oval (path along the box's A->B axis: one robot leads walking
                                  // backward, the other follows forward) instead of at a side (robots walk sideways)
    double trajBankDeg_ = 0.0;    // bank_deg: roll the box toward the inside of each turn, at most this (heading tangent)
    double trajBankGain_ = 0.0;   // roll = gain * heading rate [rad per rad/s], so the largest roll is bank_deg
    // Trajectory helpers (see reference()): the path phase th and its rate at time t (quintic over all laps); the
    // curve at th in the scenario frame: point (xs, ys), first and second derivatives; the heading rate at time t.
    void trajPhase(double t, double& th, double& thd) const;
    void trajCurve(double th, double& xs, double& ys, double& x1, double& y1, double& x2, double& y2) const;
    double trajHeadingRate(double t) const;
    double startX_ = 0.0, startY_ = 0.0, startYaw_ = 0.0;   // the scenario frame in the world (setStart)
    // Obstacles: x, y, z (height of the sphere center), radius.
    std::vector<std::vector<double>> obs_;
    int slot_[64];                     // obstacle in each slot (-1 = off); the first K are used (ablations: K != 6)
    int warnCooldown_;                 // steps until the "too many obstacles near" warning may repeat
    std::string simGrasp_;             // sim only: tape (default) or rest (untaped), see make_coop_scene.py
    double palmTilt_[4];               // each palm turned up-and-in by this angle [rad] (0 = facing)
    double squeeze_[4];                // each palm aimed this far into the box, along its normal [m]
    double pregrasp_;                  // before the grasp, palms this far out from the box [m]
    std::vector<double> simBoxHalf_;   // the sim box half sizes, if the scenario gives them
    std::string estimate_;             // payload pose for the NMPC: "palms", "box" or "hybrid"
    std::string graspZero_;            // grasp zeroing: "fk" (measured d) or "command" (the old way)
    // Grasp monitor (coordinator safety layer): stop the NMPC when the measured palms are this far
    // from where the rigid grasp constraints put them for the measured payload.
    bool graspMonOn_ = true;
    double graspMonPosM_ = 0.05;
    double graspMonRotDeg_ = 20.0;
    int graspMonCycles_ = 2;           // consecutive NMPC cycles over the limit before stopping
    double graspStartPosM_ = -1.0;     // start check: palm vs its NOMINAL grasp (-1: the default below)
    double graspStartRotDeg_ = -1.0;
    double graspStartZM_ = 0.05;       // start check, grasp_zero fk: vertical part (box resting on the palms)
    // Command monitor (coordinator safety layer): an NMPC command outside these limits is not
    // sent; the robots hold (no walking, hands at the last good command).
    bool cmdMonOn_ = true;
    double cmdStepM_ = 0.08;           // palm target change per NMPC step [m]
    double cmdStepDeg_ = 15.0;         // ... and rotation [deg]
    double cmdRotDeg_ = 35.0;          // palm target orientation from the nominal carry pose [deg]
    double cmdVelStep_[3] = {0.5, 0.5, 0.6};   // walking command change per NMPC step: vx, vy [m/s], wz [rad/s]
    double cmdBoxMin_[3] = {0.10, 0.03, 0.65};   // LEFT palm target, heading frame [m] (right: y mirrored)
    double cmdBoxMax_[3] = {0.55, 0.40, 1.10};
    int cmdCycles_ = 3;                // bad commands in a row before stopping for good
    // Obstacles from motion capture (scenario key obstacles_mocap): Motive rigid bodies Obstacle_1, _2, ...
    // in the order of the scenario's obstacles; their x, y and height replace the scenario's (radius stays).
    bool obsMocap_ = false;
    bool obsTracked_ = false;          // false (static): measured once at the start; true: updated each step
    double obsMaxOffsetM_ = 0.10;      // no start if one is farther than this from where the scenario puts it
    double obsMaxHeightOffsetM_ = 0.05; // ... or if its measured top is farther than this from the scenario's
    std::vector<int> postMocap_;       // post k is Motive body Obstacle_{postMocap_[k]} (default k + 1)
    // Paused reference (scenario key reference_pause: {start_m, stop_m, max_extra_s}): see referencePause().
    bool refPauseOn_ = false;
    double refPauseStartM_ = 0.10, refPauseStopM_ = 0.20, refPauseMaxExtraS_ = 60.0;
public:
    // Sim test only: corrupt the NMPC's command at time t of RUN, to test the command monitor.
    //   jump     palm target of `hand` moved `size` m down, for `duration` s
    //   drift    palm target of `hand` moves down at `size` m/s from t on (slow: no jump)
    //   velocity robot of `hand` gets vx + `size` m/s for `duration` s
    //   nan      a NaN in robot of `hand`'s command, for one step
    //   mocap_freeze  mocap body `body` (0 G1_A, 1 G1_B, 2 Payload) not seen for `duration` s
    //   mocap_jump    mocap body `body` reported `size` m off (x) for `duration` s
    struct Fault { double t; std::string kind; int hand; double size; double duration; int body; };
private:
    std::vector<Fault> faults_;

public:
    // yamlFile: path of the scenario. po0: payload start (from coop_nmpc_params.hpp).
    // Prints and exits on a missing file or a bad entry.
    CoopScenario(const std::string& yamlFile, const double po0[3]);

    const std::string& name() const { return name_; }
    double tsim() const { return tsim_; }
    double referenceDuration() const;   // time until the last waypoint is reached (and the trajectory, if any)
    const std::vector<std::vector<double>>& obstacles() const { return obs_; }
    // Place the scenario: its frame at the payload pose (x, y, yaw [rad]) and the reference's start
    // there, at height z. The constructor places it at po0, yaw 0 (the simulator's box).
    void setStart(double x, double y, double z, double yaw);
    // Grasp: "rest" = the box only rests on the palms (no welds), else welded in the sim.
    double palmTilt(int h) const { return palmTilt_[h]; }
    double squeeze(int h) const { return squeeze_[h]; }
    double pregrasp() const { return pregrasp_; }
    bool graspMonitorOn() const { return graspMonOn_; }
    double graspMonitorPosM() const { return graspMonPosM_; }
    double graspMonitorRotDeg() const { return graspMonRotDeg_; }
    int graspMonitorCycles() const { return graspMonCycles_; }
    // The start check (at the zeroing): how far a palm may be from its NOMINAL grasp. With grasp_zero: fk
    // the NMPC uses the measured grasp, so this only catches gross mistakes (box not on the hands, wrong
    // mocap calibration, box turned 180 deg ~ 50 cm), not placement: default 15 cm / 20 deg (hardware
    // 2026-12-11: 9.3 cm / 13 deg; sim with that placement stable). With command: the monitor's limits.
    double graspStartPosM() const { return graspStartPosM_ >= 0 ? graspStartPosM_ : (graspZero_ == "fk" ? 0.15 : graspMonPosM_); }
    double graspStartRotDeg() const { return graspStartRotDeg_ >= 0 ? graspStartRotDeg_ : graspMonRotDeg_; }
    // ... and, with grasp_zero fk, its vertical part (payload frame z): the box must rest on the palms
    // (the robots' distance varies by several cm, the palm height much less; on hardware the box sits
    // ~3 cm lower on the rubber palms than in sim): default 5 cm.
    double graspStartZM() const { return graspStartZM_; }
    bool commandMonitorOn() const { return cmdMonOn_; }
    double commandStepM() const { return cmdStepM_; }
    double commandStepDeg() const { return cmdStepDeg_; }
    double commandRotDeg() const { return cmdRotDeg_; }
    const double* commandBoxMin() const { return cmdBoxMin_; }
    const double* commandBoxMax() const { return cmdBoxMax_; }
    int commandCycles() const { return cmdCycles_; }
    const double* commandVelStep() const { return cmdVelStep_; }
    // True if the scenario's command monitor is looser than the hardware maximum: off, a palm limit above its default,
    // or a walking-step limit above 0.5 / 0.5 m/s, 0.7 rad/s (the turn step may be relaxed from 0.6 to 0.7 on
    // hardware, 2026-12-18: the stage9 sims needed 0.61-0.62). The coordinator refuses such a scenario on hardware.
    bool commandMonitorLoosened() const
    {
        return !cmdMonOn_ || cmdStepM_ > 0.08 || cmdStepDeg_ > 15.0 || cmdRotDeg_ > 35.0 || cmdVelStep_[0] > 0.5 ||
               cmdVelStep_[1] > 0.5 || cmdVelStep_[2] > 0.7;
    }
    const std::vector<Fault>& faults() const { return faults_; }
    // Payload pose for the NMPC once a resting box is released:
    //   palms  fitted to the four palms: the box follows the hands (cradle)
    //   box    measured on the box: the hands follow the box
    //   hybrid x, y, yaw from the box (side palms press its real faces), height, roll, pitch from
    //          the palms (the box rests on them: the hands must not chase it down when it tilts)
    // Welded scenarios always use the box.
    const std::string& estimate() const { return estimate_; }
    // Grasp zeroing at the start (box on the hands): "fk" = measure each palm on the box from mocap +
    // forward kinematics, give it to the NMPC as its grasp point r_h, and subtract the policy's
    // tracking error from every hand command; "command" = the commanded palm poses vs the nominal
    // grasp, added to the palm targets (before 2026-12-11).
    const std::string& graspZero() const { return graspZero_; }
    void setEstimate(const std::string& e) { estimate_ = e; }   // command-line override (sim tests)
    // Grasp geometry (r, xibar per hand) and box size as CSV, for the plots.
    void writeLayoutFile(const std::string& path, const CoopNMPCParams& P) const;

    // Payload reference at time t: [po_d(3); vec(Ro_d)(9); uo_d(6)].
    void reference(double t, double ref[COOP_NREF]) const;
    // At t, t + Ts, ..., t + N Ts (18 x (N+1), column after column).
    void referenceHorizon(double t, double Ts, int N, std::vector<double>& ref) const;
    // ... with the reference clock running at `rate` (paused reference): nodes at t + k Ts rate, velocities x rate.
    void referenceHorizon(double t, double Ts, int N, double rate, std::vector<double>& ref) const;

    // Put the obstacles nearest to the formation in the slots and write the solver's obstacle
    // parameters (COOP_NOBS_PAR per slot). "Nearest": to the closest of the payload and the two
    // pelvises, all taken from the state x. Warns if a near obstacle got no slot.
    void updateSlots(const double x[COOP_NX], std::vector<double>& obsPar, int K = COOP_NOBS_SLOTS);
    void resetSlots();

    // Obstacles from motion capture (obstacles_mocap: {mode: static | tracked, max_offset_m, max_height_offset_m}):
    //   static   each obstacle's x, y and top measured once, when the run starts (it may be hidden later, e.g.
    //            under the box), then fixed;  tracked  updated every step while seen, kept when not seen.
    // Top = marker z - obstacle_marker_above_top_m (mocap.yaml, hardware); the NMPC sphere centre = top - radius.
    // The scenario's own x, y, z (in its frame, placed at the box) are where each is expected: the start is
    // refused if a measured one is farther than max_offset_m from it (default 0.10 m) or its top farther than
    // max_height_offset_m from the scenario's top z + r (default 0.05 m).
    bool obstaclesFromMocap() const { return obsMocap_; }
    bool obstaclesTracked() const { return obsTracked_; }
    double obstacleMaxOffsetM() const { return obsMaxOffsetM_; }
    double obstacleMaxHeightOffsetM() const { return obsMaxHeightOffsetM_; }
    // Paused reference: the coordinator runs the reference on its own clock, which advances at full speed while
    // the box lags the reference by less than start_m ALONG its direction of motion (top view), slower in between,
    // and stops beyond stop_m: a blocked box makes the reference wait instead of running ahead. Sideways offsets and
    // heights do not count (a sideways dodge or a duck does not pause it); while the reference stands still (holds)
    // the clock always runs. The NMPC's whole horizon runs at the same rate.
    // The run ends when that clock reaches the end of the run, or after max_extra_s more seconds than planned.
    bool referencePauseOn() const { return refPauseOn_; }
    // Fraction of real time the reference clock advances, for a box this far (top view) from the reference.
    double referenceRate(double errM) const
    {
        if (!refPauseOn_ || errM <= refPauseStartM_) return 1.0;
        if (errM >= refPauseStopM_) return 0.0;
        return (refPauseStopM_ - errM) / (refPauseStopM_ - refPauseStartM_);
    }
    double referencePauseMaxExtraS() const { return refPauseOn_ ? refPauseMaxExtraS_ : 0.0; }
    int numObstacles() const { return static_cast<int>(obs_.size()); }   // posts + bar spheres
    int numPosts() const { return static_cast<int>(obsScen_.size()); }   // the file's obstacles: obs_[0 .. numPosts - 1]
    // Post k's Motive body: Obstacle_{postMocap(k)} (obstacles_mocap posts: [k1, k2, ...]; default Obstacle_{k+1}).
    int postMocap(int k) const { return k < static_cast<int>(postMocap_.size()) ? postMocap_[k] : k + 1; }
    // Bars (see the top of this file). Centre and axis in the world; expected = the scenario's, placed by setStart.
    int numBars() const { return static_cast<int>(barsScen_.size()); }
    const Bar& bar(int i) const { return barsScen_[i]; }
    const Eigen::Vector3d& barCenter(int i) const { return barC_[i]; }
    const Eigen::Vector3d& barAxis(int i) const { return barA_[i]; }
    const Eigen::Vector3d& barCenterExpected(int i) const { return barCExp_[i]; }
    const Eigen::Vector3d& barAxisExpected(int i) const { return barAExp_[i]; }
    // Move bar i (world centre, axis toward its marker end; normalized here) and rebuild its spheres.
    void setBarPose(int i, const Eigen::Vector3d& c, const Eigen::Vector3d& a);
    // Move obstacle k (world frame, after setStart) to x, y, z (z = sphere centre = top - radius); radius stays.
    void setObstacleXYZ(int k, double x, double y, double z) { obs_[k][0] = x; obs_[k][1] = y; obs_[k][2] = z; }

    // Obstacles as CSV (x,y,z,radius), for the plots.
    void writeObstacleFile(const std::string& path) const;
};

#endif
