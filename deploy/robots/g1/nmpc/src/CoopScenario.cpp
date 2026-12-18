#include "CoopScenario.hpp"

#include <yaml-cpp/yaml.h>
#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>

CoopScenario::CoopScenario(const std::string& yamlFile, const double po0[3])
{
    YAML::Node root;
    try {
        root = YAML::LoadFile(yamlFile);
    } catch (const std::exception& e) {
        std::cerr << "CoopScenario: cannot read " << yamlFile << ": " << e.what() << std::endl;
        exit(1);
    }
    // Name: from the file if given, else the file name without folder and .yaml
    std::string stem = yamlFile.substr(yamlFile.find_last_of('/') + 1);
    stem = stem.substr(0, stem.find(".yaml"));
    name_ = root["name"] ? root["name"].as<std::string>() : stem;
    tsim_ = root["tsim"].as<double>();

    // Start: the payload's initial pose (the box on its stand), level, yaw 0.
    double t = 0.0;
    const double deg = M_PI / 180.0;
    for (const auto& w : root["waypoints"]) {
        const std::vector<double> v = w.as<std::vector<double>>();
        const double T = v.empty() ? 0.0 : v.back();
        if ((v.size() != 5 && v.size() != 7) || T <= 0.0) {
            std::cerr << "CoopScenario: each waypoint is [x, y, z, yaw_deg, duration_s > 0] or "
                      << "[x, y, z, roll_deg, pitch_deg, yaw_deg, duration_s > 0]" << std::endl;
            exit(1);
        }
        if (v.size() == 5) {
            wpScen_.push_back({v[0], v[1], v[2], 0.0, 0.0, v[3] * deg});
        } else {
            wpScen_.push_back({v[0], v[1], v[2], v[3] * deg, v[4] * deg, v[5] * deg});
        }
        segStart_.push_back(t);
        segT_.push_back(T);
        t += T;
    }
    if (segT_.empty()) {
        std::cerr << "CoopScenario: no waypoints in " << yamlFile << std::endl;
        exit(1);
    }
    if (root["obstacles"]) {
        for (const auto& o : root["obstacles"]) {
            const std::vector<double> v = o.as<std::vector<double>>();
            // Optional 5th number: 1 = hanging from above (drawn differently; same barrier).
            if ((v.size() != 4 && v.size() != 5) || v[3] <= 0.0) {
                std::cerr << "CoopScenario: each obstacle is [x, y, z, radius > 0] or [x, y, z, radius, hanging]" << std::endl;
                exit(1);
            }
            obsScen_.push_back({v[0], v[1], v[2], v[3]});
        }
    }
    // Bars: {pose: [x, y, z, yaw_deg(, pitch_deg)], length, radius, spheres (default 6), mocap (Obstacle_k, default 0)}
    if (root["bars"]) {
        for (const auto& b : root["bars"]) {
            const std::vector<double> p = b["pose"] ? b["pose"].as<std::vector<double>>() : std::vector<double>{};
            Bar bar{0, 0, 0, 0, 0, b["length"] ? b["length"].as<double>() : 0.0, b["radius"] ? b["radius"].as<double>() : 0.0,
                    b["spheres"] ? b["spheres"].as<int>() : 6, b["mocap"] ? b["mocap"].as<int>() : 0};
            if ((p.size() != 4 && p.size() != 5) || bar.length <= 0.0 || bar.radius <= 0.0 || bar.spheres < 1 || bar.mocap < 0) {
                std::cerr << "CoopScenario: each bar is {pose: [x, y, z, yaw_deg(, pitch_deg)], length > 0, radius > 0, "
                             "spheres >= 1, mocap: k (Obstacle_k, optional)}" << std::endl;
                exit(1);
            }
            bar.x = p[0]; bar.y = p[1]; bar.z = p[2]; bar.yaw = p[3] * deg; bar.pitch = p.size() > 4 ? p[4] * deg : 0.0;
            barsScen_.push_back(bar);
        }
    }
    setStart(po0[0], po0[1], po0[2], 0.0);
    simGrasp_ = root["sim_grasp"] ? root["sim_grasp"].as<std::string>() : "tape";
    if (simGrasp_ != "tape" && simGrasp_ != "rest") {
        std::cerr << "CoopScenario: sim_grasp is tape or rest" << std::endl;
        exit(1);
    }
    if (root["nmpc_layout"]) {
        std::cerr << "CoopScenario: nmpc_layout is gone (one pose: the carry pose); remove it" << std::endl;
        exit(1);
    }
    // Per hand (order 1L 1R 2L 2R) or one number for all four.
    auto perHand = [&](const char* key, double scale, double fallback, double out[4]) {
        for (int h = 0; h < 4; h++) out[h] = fallback;
        if (!root[key]) return;
        if (root[key].IsSequence()) {
            const std::vector<double> v = root[key].as<std::vector<double>>();
            if (v.size() != 4) {
                std::cerr << "CoopScenario: " << key << " needs 4 numbers (1L 1R 2L 2R) or one" << std::endl;
                exit(1);
            }
            for (int h = 0; h < 4; h++) out[h] = v[h] * scale;
        } else {
            for (int h = 0; h < 4; h++) out[h] = root[key].as<double>() * scale;
        }
    };
    perHand("palm_tilt_deg", M_PI / 180.0, 45.0 * M_PI / 180.0, palmTilt_);   // default: the carry pose (45 deg)
    perHand("squeeze_m", 1.0, 0.0, squeeze_);
    pregrasp_ = root["pregrasp_m"] ? root["pregrasp_m"].as<double>() : 0.04;
    if (root["sim_box"] && root["sim_box"]["half"]) simBoxHalf_ = root["sim_box"]["half"].as<std::vector<double>>();
    graspZero_ = root["grasp_zero"] ? root["grasp_zero"].as<std::string>() : "fk";
    if (graspZero_ != "fk" && graspZero_ != "command") {
        std::cerr << "CoopScenario: grasp_zero is fk or command" << std::endl;
        exit(1);
    }
    estimate_ = root["payload_estimate"] ? root["payload_estimate"].as<std::string>() : "box";
    if (estimate_ != "palms" && estimate_ != "box" && estimate_ != "hybrid") {
        std::cerr << "CoopScenario: payload_estimate is palms, box or hybrid" << std::endl;
        exit(1);
    }
    // Optional grasp_monitor: {enabled: true, pos_m: 0.05, rot_deg: 20, cycles: 2, start_pos_m, start_rot_deg}
    // Optional command_monitor: {enabled, step_m, step_deg, rot_deg, box_min: [x,y,z], box_max: [x,y,z], cycles}
    if (const YAML::Node cm = root["command_monitor"]) {
        if (cm["enabled"]) cmdMonOn_ = cm["enabled"].as<bool>();
        if (cm["step_m"]) cmdStepM_ = cm["step_m"].as<double>();
        if (cm["step_deg"]) cmdStepDeg_ = cm["step_deg"].as<double>();
        if (cm["rot_deg"]) cmdRotDeg_ = cm["rot_deg"].as<double>();
        if (cm["cycles"]) cmdCycles_ = cm["cycles"].as<int>();
        if (cm["vel_step"]) {   // [vx, vy, wz] per NMPC step
            const std::vector<double> v = cm["vel_step"].as<std::vector<double>>();
            if (v.size() != 3) {
                std::cerr << "CoopScenario: command_monitor vel_step needs 3 numbers (vx, vy, wz per step)" << std::endl;
                exit(1);
            }
            for (int i = 0; i < 3; i++) cmdVelStep_[i] = v[i];
        }
        for (const char* key : {"box_min", "box_max"}) {
            if (!cm[key]) continue;
            const std::vector<double> v = cm[key].as<std::vector<double>>();
            if (v.size() != 3) {
                std::cerr << "CoopScenario: command_monitor " << key << " needs 3 numbers" << std::endl;
                exit(1);
            }
            double* out = std::string(key) == "box_min" ? cmdBoxMin_ : cmdBoxMax_;
            for (int i = 0; i < 3; i++) out[i] = v[i];
        }
    }
    // Optional test_faults (sim tests): [{t, kind, hand, size, duration}, ...]
    if (const YAML::Node tf = root["test_faults"]) {
        for (const YAML::Node& f : tf) {
            Fault x{f["t"].as<double>(), f["kind"].as<std::string>(), f["hand"] ? f["hand"].as<int>() : 0,
                    f["size"] ? f["size"].as<double>() : 0.0, f["duration"] ? f["duration"].as<double>() : 0.1,
                    f["body"] ? f["body"].as<int>() : 0};
            if (x.kind != "jump" && x.kind != "drift" && x.kind != "velocity" && x.kind != "nan" &&
                x.kind != "mocap_freeze" && x.kind != "mocap_jump") {
                std::cerr << "CoopScenario: test fault kind is jump, drift, velocity, nan, mocap_freeze or mocap_jump"
                          << std::endl;
                exit(1);
            }
            faults_.push_back(x);
        }
    }
    if (const YAML::Node om = root["obstacles_mocap"]) {
        obsMocap_ = true;
        const std::string mode = om["mode"] ? om["mode"].as<std::string>() : "static";
        if (mode != "static" && mode != "tracked") {
            std::cerr << "CoopScenario: obstacles_mocap mode is static or tracked" << std::endl;
            exit(1);
        }
        obsTracked_ = mode == "tracked";
        if (om["max_offset_m"]) obsMaxOffsetM_ = om["max_offset_m"].as<double>();
        if (om["posts"]) {   // which Motive body Obstacle_k each post is, in the order of obstacles
            postMocap_ = om["posts"].as<std::vector<int>>();
            if (postMocap_.size() != obsScen_.size() ||
                std::any_of(postMocap_.begin(), postMocap_.end(), [](int k) { return k < 1; })) {
                std::cerr << "CoopScenario: obstacles_mocap posts needs one Obstacle number (>= 1) per obstacle" << std::endl;
                exit(1);
            }
        }
        if (om["max_height_offset_m"]) obsMaxHeightOffsetM_ = om["max_height_offset_m"].as<double>();
        if (obsScen_.empty() && barsScen_.empty()) {
            std::cerr << "CoopScenario: obstacles_mocap without obstacles or bars" << std::endl;
            exit(1);
        }
        for (const Bar& b : barsScen_) {
            if (b.mocap < 1) {
                std::cerr << "CoopScenario: with obstacles_mocap each bar needs mocap: k (its Motive body Obstacle_k)" << std::endl;
                exit(1);
            }
        }
    }
    if (const YAML::Node rp = root["reference_pause"]) {
        refPauseOn_ = true;
        if (rp["start_m"]) refPauseStartM_ = rp["start_m"].as<double>();
        if (rp["stop_m"]) refPauseStopM_ = rp["stop_m"].as<double>();
        if (rp["max_extra_s"]) refPauseMaxExtraS_ = rp["max_extra_s"].as<double>();
        if (refPauseStartM_ <= 0.0 || refPauseStopM_ <= refPauseStartM_ || refPauseMaxExtraS_ < 0.0) {
            std::cerr << "CoopScenario: reference_pause needs 0 < start_m < stop_m and max_extra_s >= 0" << std::endl;
            exit(1);
        }
    }
    if (const YAML::Node gm = root["grasp_monitor"]) {
        if (gm["enabled"]) graspMonOn_ = gm["enabled"].as<bool>();
        if (gm["pos_m"]) graspMonPosM_ = gm["pos_m"].as<double>();
        if (gm["rot_deg"]) graspMonRotDeg_ = gm["rot_deg"].as<double>();
        if (gm["cycles"]) graspMonCycles_ = gm["cycles"].as<int>();
        if (gm["start_pos_m"]) graspStartPosM_ = gm["start_pos_m"].as<double>();
        if (gm["start_rot_deg"]) graspStartRotDeg_ = gm["start_rot_deg"].as<double>();
        if (gm["start_z_m"]) graspStartZM_ = gm["start_z_m"].as<double>();
    }
    resetSlots();
    std::printf("Scenario %s: %zu waypoints, %zu obstacles, reference %.0f s, run %.0f s, box %s\n"
                "  palm tilt %.0f %.0f %.0f %.0f deg, squeeze %.3f %.3f %.3f %.3f m, pre-grasp %.3f m\n",
                name_.c_str(), segT_.size(), obs_.size(), referenceDuration(), tsim_, simGrasp_ == "tape" ? "taped" : "NOT taped",
                palmTilt_[0] * 180 / M_PI, palmTilt_[1] * 180 / M_PI, palmTilt_[2] * 180 / M_PI, palmTilt_[3] * 180 / M_PI,
                squeeze_[0], squeeze_[1], squeeze_[2], squeeze_[3], pregrasp_);
    if (graspMonOn_)
        std::printf("  grasp monitor: stop when a palm is > %.1f cm or %.0f deg off its grasp for %d cycles\n",
                    100 * graspMonPosM_, graspMonRotDeg_, graspMonCycles_);
    else
        std::printf("  grasp monitor: OFF\n");
    if (obsMocap_ && !obsScen_.empty())
        std::printf("  obstacles: %zu from motion capture (Obstacle_1..%zu, x, y and height), %s; no start if one is "
                    "> %.1f cm from where the scenario puts it or its top > %.1f cm from the scenario's\n",
                    obsScen_.size(), obsScen_.size(),
                    obsTracked_ ? "updated every step (kept while not seen)" : "measured once at the start",
                    100 * obsMaxOffsetM_, 100 * obsMaxHeightOffsetM_);
    for (int i = 0; i < numBars(); i++) {
        const Bar& b = barsScen_[i];
        const double s = b.length / b.spheres;
        std::printf("  bar %d: %.2f m long, radius %.3f m, centre (%.2f, %.2f) axis height %.2f m, yaw %.0f deg, pitch %.0f deg (scenario "
                    "frame); %d spheres of radius %.3f m every %.3f m%s\n", i + 1, b.length, b.radius, b.x, b.y, b.z,
                    b.yaw * 180 / M_PI, b.pitch * 180 / M_PI, b.spheres, std::sqrt(b.radius * b.radius + 0.25 * s * s), s,
                    obsMocap_ ? (" from mocap body Obstacle_" + std::to_string(b.mocap)).c_str() : "");
    }
    if (graspZero_ == "fk")
        std::printf("  grasp zeroing: measured (FK + mocap); no start if a palm is > %.1f cm (%.1f cm vertically) or "
                    "%.0f deg from its nominal grasp\n", 100 * graspStartPosM(), 100 * graspStartZM_, graspStartRotDeg());
    else
        std::printf("  grasp zeroing: commanded palms (old); no start if a palm is > %.1f cm or %.0f deg from its "
                    "nominal grasp\n", 100 * graspStartPosM(), graspStartRotDeg());
    if (cmdMonOn_)
        std::printf("  command monitor%s: walking step <= %.2f / %.2f m/s, %.2f rad/s; palm step <= %.0f cm / %.0f deg, palm in x [%.2f %.2f] |y| [%.2f %.2f] "
                    "z [%.2f %.2f] m, <= %.0f deg from the carry pose; %d bad in a row stop\n",
                    commandMonitorLoosened() ? " (LOOSENED: sim only)" : (cmdVelStep_[2] > 0.6 ? " (turn step relaxed)" : ""), cmdVelStep_[0], cmdVelStep_[1], cmdVelStep_[2],
                    100 * cmdStepM_, cmdStepDeg_, cmdBoxMin_[0], cmdBoxMax_[0], cmdBoxMin_[1], cmdBoxMax_[1],
                    cmdBoxMin_[2], cmdBoxMax_[2], cmdRotDeg_, cmdCycles_);
    else
        std::printf("  command monitor: OFF\n");
    if (refPauseOn_)
        std::printf("  reference pauses while the box is behind it: full speed within %.0f cm, stopped beyond %.0f cm "
                    "(top view); at most %.0f s longer than planned\n", 100 * refPauseStartM_, 100 * refPauseStopM_,
                    refPauseMaxExtraS_);
    for (const Fault& f : faults_)
        std::printf("  TEST FAULT at t = %.1f s: %s, hand %d, body %d, size %.2f, %.2f s\n", f.t, f.kind.c_str(),
                    f.hand, f.body, f.size, f.duration);
}

void CoopScenario::setStart(double x, double y, double z, double yaw)
{
    const double c = std::cos(yaw), s = std::sin(yaw);
    wp_.clear();
    wp_.push_back({x, y, z, 0.0, 0.0, yaw});
    for (const auto& w : wpScen_)   // x, y turned and moved; height absolute; yaw added
        wp_.push_back({x + c * w[0] - s * w[1], y + s * w[0] + c * w[1], w[2], w[3], w[4], yaw + w[5]});
    obs_.clear();
    for (const auto& o : obsScen_) obs_.push_back({x + c * o[0] - s * o[1], y + s * o[0] + c * o[1], o[2], o[3]});
    // Bars: centre turned and moved like the obstacles (height absolute), axis yaw added; then their spheres.
    barC_.clear(); barA_.clear();
    for (const Bar& b : barsScen_) {
        barC_.emplace_back(x + c * b.x - s * b.y, y + s * b.x + c * b.y, b.z);
        barA_.emplace_back(std::cos(b.pitch) * std::cos(b.yaw + yaw), std::cos(b.pitch) * std::sin(b.yaw + yaw),
                           std::sin(b.pitch));
        for (int j = 0; j < b.spheres; j++) obs_.push_back({0.0, 0.0, 0.0, 0.0});
    }
    barCExp_ = barC_;
    barAExp_ = barA_;
    for (int i = 0; i < numBars(); i++) rebuildBarSpheres(i);
}

void CoopScenario::setBarPose(int i, const Eigen::Vector3d& c, const Eigen::Vector3d& a)
{
    barC_[i] = c;
    barA_[i] = a.normalized();
    rebuildBarSpheres(i);
}

void CoopScenario::rebuildBarSpheres(int i)
{
    int first = numPosts();
    for (int j = 0; j < i; j++) first += barsScen_[j].spheres;
    const Bar& b = barsScen_[i];
    const double s = b.length / b.spheres;                       // one piece of the bar per sphere
    const double r = std::sqrt(b.radius * b.radius + 0.25 * s * s);   // covers the piece's whole cross-section
    for (int j = 0; j < b.spheres; j++) {
        const Eigen::Vector3d p = barC_[i] + barA_[i] * (-0.5 * b.length + s * (j + 0.5));
        obs_[first + j] = {p.x(), p.y(), p.z(), r};
    }
}

double CoopScenario::referenceDuration() const
{
    return segStart_.back() + segT_.back();
}

void CoopScenario::reference(double t, double ref[COOP_NREF]) const
{
    // Find the segment of time t (before the start: the first; after the end: the last, finished).
    int i = 0;
    while (i + 1 < static_cast<int>(segT_.size()) && t >= segStart_[i + 1]) i++;
    double tau = (t - segStart_[i]) / segT_[i];
    if (tau < 0.0) tau = 0.0;
    if (tau > 1.0) tau = 1.0;
    const double s = 10 * std::pow(tau, 3) - 15 * std::pow(tau, 4) + 6 * std::pow(tau, 5);
    const double ds = (30 * tau * tau - 60 * std::pow(tau, 3) + 30 * std::pow(tau, 4)) / segT_[i];
    const std::vector<double>& a = wp_[i];
    const std::vector<double>& b = wp_[i + 1];
    for (int k = 0; k < 3; k++) {
        ref[k] = a[k] + s * (b[k] - a[k]);
        ref[12 + k] = ds * (b[k] - a[k]);
    }
    // Angles ramp like the position: roll, pitch, yaw and their rates.
    const double roll = a[3] + s * (b[3] - a[3]), dRoll = ds * (b[3] - a[3]);
    const double pitch = a[4] + s * (b[4] - a[4]), dPitch = ds * (b[4] - a[4]);
    const double yaw = a[5] + s * (b[5] - a[5]), dYaw = ds * (b[5] - a[5]);
    const Eigen::Matrix3d Rz = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d Ry = Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const Eigen::Matrix3d Rx = Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()).toRotationMatrix();
    const Eigen::Matrix3d R = Rz * Ry * Rx;
    // vec(R), column after column
    for (int col = 0; col < 3; col++)
        for (int row = 0; row < 3; row++) ref[3 + 3 * col + row] = R(row, col);
    // Spatial (world-frame) angular velocity of Rz Ry Rx with ramped angles:
    // w = yaw' z + pitch' (Rz y) + roll' (Rz Ry x). Yaw only: (0, 0, yaw'), as in the advisor's code.
    const Eigen::Vector3d w = dYaw * Eigen::Vector3d::UnitZ() + dPitch * (Rz * Eigen::Vector3d::UnitY())
                            + dRoll * (Rz * Ry * Eigen::Vector3d::UnitX());
    ref[15] = w.x();
    ref[16] = w.y();
    ref[17] = w.z();
}

void CoopScenario::referenceHorizon(double t, double Ts, int N, std::vector<double>& ref) const
{
    ref.assign(COOP_NREF * (N + 1), 0.0);
    for (int k = 0; k <= N; k++) {
        reference(t + k * Ts, ref.data() + COOP_NREF * k);
    }
}

void CoopScenario::referenceHorizon(double t, double Ts, int N, double rate, std::vector<double>& ref) const
{
    ref.assign(COOP_NREF * (N + 1), 0.0);
    for (int k = 0; k <= N; k++) {
        double* r = ref.data() + COOP_NREF * k;
        reference(t + k * Ts * rate, r);
        for (int i = 12; i < 18; i++) r[i] *= rate;   // the feed-forward velocity slows with the clock
    }
}

void CoopScenario::resetSlots()
{
    for (int l = 0; l < COOP_NOBS_SLOTS; l++) slot_[l] = -1;
    warnCooldown_ = 0;
}

void CoopScenario::updateSlots(const double x[COOP_NX], std::vector<double>& obsPar)
{
    const int K = COOP_NOBS_SLOTS;
    const int n = static_cast<int>(obs_.size());

    // 1. Distance from the formation (closest of payload, pelvis 1, pelvis 2) to each
    //    obstacle's surface, top view. State: b1 = x[0..2], b2 = x[3..5], po = x[54..56].
    const double pts[3][2] = {{x[54], x[55]}, {x[0], x[1]}, {x[3], x[4]}};
    std::vector<int> order(n);
    std::vector<double> dist(n);
    for (int j = 0; j < n; j++) {
        order[j] = j;
        dist[j] = 1e9;
        for (int k = 0; k < 3; k++) {
            const double d = std::hypot(obs_[j][0] - pts[k][0], obs_[j][1] - pts[k][1]) - obs_[j][3];
            dist[j] = std::min(dist[j], d);
        }
    }
    std::sort(order.begin(), order.end(), [&](int a, int b) { return dist[a] < dist[b]; });
    const int nWanted = std::min(n, K);
    std::vector<bool> wanted(n, false);
    for (int j = 0; j < nWanted; j++) wanted[order[j]] = true;

    // 2. Keep the slots whose obstacle is still wanted; free the others.
    std::vector<bool> placed(n, false);
    for (int l = 0; l < K; l++) {
        if (slot_[l] >= 0 && wanted[slot_[l]]) {
            placed[slot_[l]] = true;
        } else {
            slot_[l] = -1;
        }
    }
    // 3. Wanted obstacles without a slot go into the free slots, nearest first.
    for (int j = 0; j < nWanted; j++) {
        const int o = order[j];
        if (placed[o]) continue;
        for (int l = 0; l < K; l++) {
            if (slot_[l] < 0) {
                slot_[l] = o;
                placed[o] = true;
                break;
            }
        }
    }

    // 4. Solver parameters: x, y, z, radius, active.
    obsPar.assign(COOP_NOBS_PAR * K, 0.0);
    for (int l = 0; l < K; l++) {
        if (slot_[l] < 0) continue;   // off: all zero, active = 0
        const std::vector<double>& o = obs_[slot_[l]];
        for (int k = 0; k < 4; k++) obsPar[COOP_NOBS_PAR * l + k] = o[k];
        obsPar[COOP_NOBS_PAR * l + 4] = 1.0;
    }

    // 5. The slots only see the K nearest. The formation moves at most ~1 m within the 2 s
    //    horizon, so an obstacle left out but within 1.2 m could matter: say so (at most every 5 s).
    if (warnCooldown_ > 0) warnCooldown_--;
    if (n > K && dist[order[K]] < 1.2 && warnCooldown_ == 0) {
        std::printf("[scenario] warning: obstacle %d is %.2f m away but all %d slots are taken\n",
                    order[K], dist[order[K]], K);
        warnCooldown_ = 50;
    }
}

void CoopScenario::writeObstacleFile(const std::string& path) const
{
    std::ofstream f(path);
    f << "x,y,z,radius\n";
    for (const auto& o : obs_) f << o[0] << "," << o[1] << "," << o[2] << "," << o[3] << "\n";
}

void CoopScenario::writeLayoutFile(const std::string& path, const CoopNMPCParams& P) const
{
    std::ofstream f(path);
    f << "hand,rx,ry,rz,xibar_x,xibar_y,xibar_z,box_hx,box_hy,box_hz\n";
    for (int h = 0; h < 4; h++) {
        f << h + 1;
        for (int i = 0; i < 3; i++) f << "," << P.r[h][i];
        for (int i = 0; i < 3; i++) f << "," << P.xibar[h][i];
        for (int i = 0; i < 3; i++) f << "," << (simBoxHalf_.size() == 3 ? simBoxHalf_[i] : P.box[i]);
        f << "\n";
    }
}
