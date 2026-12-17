// MocapConfig: config/mocap.yaml for the coordinator (g1_coop_nmpc) and g1_mocap_check: which
// bridge body is which, the safety limits, and (hardware only) where the torso_link and the NMPC
// payload frame sit in the Motive rigid bodies.
#ifndef MOCAP_CONFIG_HPP
#define MOCAP_CONFIG_HPP

#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>

#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "MocapReceiver.hpp"

// Motion capture (config/mocap.yaml): which bridge body is which, and (hardware only) where the
// torso_link and the NMPC payload frame sit in the Motive rigid bodies.
struct MocapConfig
{
    int port = 15000;
    int id[3] = {0, 1, 2};                                    // robot A torso, robot B torso, payload
    std::vector<int> obstacleIds;                             // Obstacle_1, _2, ... (optional; scenario obstacles_mocap)
    double obstacleMarkerAboveTop = 0.0;                      // hardware: obstacle top = marker z - this [m]
    Eigen::Isometry3d torsoOffset[2] = {Eigen::Isometry3d::Identity(),  // torso_link in the rigid body
                                        Eigen::Isometry3d::Identity()}; // of robot A, robot B
    Eigen::Isometry3d payloadOffset = Eigen::Isometry3d::Identity();  // payload frame in the rigid body
    MocapLimits limits;                                       // per body: stale, jump, re-acquire
    int cycles = 3;                                           // bad NMPC cycles in a row before stopping
    double pelvisZ[2] = {0.60, 0.95}, payloadZ[2] = {0.55, 1.20}, maxTiltDeg = 30.0, robotDist[2] = {0.75, 1.60};
};

inline Eigen::Isometry3d readOffset(const YAML::Node& n)
{
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    if (!n) return T;
    const std::vector<double> p = n["pos"].as<std::vector<double>>();
    const std::vector<double> rpy = n["rpy_deg"].as<std::vector<double>>();
    T.translation() = Eigen::Vector3d(p[0], p[1], p[2]);
    T.linear() = (Eigen::AngleAxisd(rpy[2] * M_PI / 180, Eigen::Vector3d::UnitZ()) *
                  Eigen::AngleAxisd(rpy[1] * M_PI / 180, Eigen::Vector3d::UnitY()) *
                  Eigen::AngleAxisd(rpy[0] * M_PI / 180, Eigen::Vector3d::UnitX())).toRotationMatrix();
    return T;
}

// hardware = false: the simulator's bridge sends the torso_link and payload frames themselves, so
// the offsets are identity.
inline MocapConfig loadMocapConfig(const std::string& path, bool hardware)
{
    MocapConfig c;
    const YAML::Node root = YAML::LoadFile(path);
    c.port = root["udp_port"].as<int>();
    c.id[0] = root["bodies"]["robot_a"].as<int>();
    c.id[1] = root["bodies"]["robot_b"].as<int>();
    c.id[2] = root["bodies"]["payload"].as<int>();
    for (int i = 0; i < 3; i++) {
        if (c.id[i] < 0 || c.id[i] >= MOCAP_MAX_BODIES) {
            std::cerr << path << ": body ids must be 0.." << MOCAP_MAX_BODIES - 1 << std::endl;
            exit(1);
        }
    }
    if (root["bodies"]["obstacles"]) {                          // Obstacle_1, _2, ... in scenario order
        c.obstacleIds = root["bodies"]["obstacles"].as<std::vector<int>>();
        for (int id : c.obstacleIds) {
            if (id < 0 || id >= MOCAP_MAX_BODIES) {
                std::cerr << path << ": body ids must be 0.." << MOCAP_MAX_BODIES - 1 << std::endl;
                exit(1);
            }
        }
    }
    if (hardware) {
        c.torsoOffset[0] = readOffset(root["torso_offset_a"]);   // each robot's own rigid body
        c.torsoOffset[1] = readOffset(root["torso_offset_b"]);
        c.payloadOffset = readOffset(root["payload_offset"]);
        // Optional: without the key the marker z is taken as the obstacle's top. (The simulator sends the top.)
        if (root["obstacle_marker_above_top_m"])
            c.obstacleMarkerAboveTop = root["obstacle_marker_above_top_m"].as<double>();
    }
    const YAML::Node sf = root["safety"];
    c.limits.staleS = sf["stale_s"].as<double>();
    c.limits.jumpM = sf["jump_m"].as<double>();
    c.limits.jumpDeg = sf["jump_deg"].as<double>();
    c.limits.vmax = sf["vmax"].as<double>();
    c.limits.wmaxDeg = sf["wmax_deg"].as<double>();
    c.limits.reacquireFrames = sf["reacquire_frames"].as<int>();
    c.cycles = sf["cycles"].as<int>();
    const auto range = [&](const char* key, double out[2]) {
        const std::vector<double> v = sf[key].as<std::vector<double>>();
        out[0] = v[0];
        out[1] = v[1];
    };
    range("pelvis_z", c.pelvisZ);
    range("payload_z", c.payloadZ);
    range("robot_distance", c.robotDist);
    c.maxTiltDeg = sf["max_tilt_deg"].as<double>();
    return c;
}

// A body's pose as a transform (rotation + translation).
inline Eigen::Isometry3d bodyPose(const MocapBody& b)
{
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = b.q.toRotationMatrix();
    T.translation() = b.p;
    return T;
}

#endif
