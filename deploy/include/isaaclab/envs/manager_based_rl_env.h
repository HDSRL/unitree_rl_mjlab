// Copyright (c) 2025, Unitree Robotics Co., Ltd.
// All rights reserved.

#pragma once

#include <eigen3/Eigen/Dense>
#include <yaml-cpp/yaml.h>
#include "isaaclab/manager/observation_manager.h"
#include "isaaclab/manager/action_manager.h"
#include "isaaclab/assets/articulation/articulation.h"
#include "isaaclab/algorithms/algorithms.h"
#include <iostream>
#include "isaaclab/utils/utils.h"

namespace isaaclab
{

class ObservationManager;
class ActionManager;

class ManagerBasedRLEnv
{
public:
    // Constructor
    ManagerBasedRLEnv(YAML::Node cfg, std::shared_ptr<Articulation> robot_)
    :cfg(cfg), robot(std::move(robot_))
    {
        // Parse configuration
        this->step_dt = cfg["step_dt"].as<float>();
        robot->data.joint_ids_map = cfg["joint_ids_map"].as<std::vector<float>>();
        robot->data.joint_pos.resize(robot->data.joint_ids_map.size());
        robot->data.joint_vel.resize(robot->data.joint_ids_map.size());

        { // default joint positions
            auto default_joint_pos = cfg["default_joint_pos"].as<std::vector<float>>();
            robot->data.default_joint_pos = Eigen::VectorXf::Map(default_joint_pos.data(), default_joint_pos.size());
        }
        { // joint stiffness and damping
            robot->data.joint_stiffness = cfg["stiffness"].as<std::vector<float>>();
            robot->data.joint_damping = cfg["damping"].as<std::vector<float>>();
        }

        robot->update();

        // load managers
        action_manager = std::make_unique<ActionManager>(cfg["actions"], this);
        observation_manager = std::make_unique<ObservationManager>(cfg["observations"], this);
    }

    void reset()
    {
        global_phase = 0;
        hand_goal.clear(); // empty = "start from the default on the next hand_command call"
        hand_target.clear();
        hand_goal_quat.clear();
        hand_target_quat.clear();
        episode_length = 0;
        robot->update();
        action_manager->reset();
        observation_manager->reset();
        
    }

    void step()
    {
        episode_length += 1;
        robot->update();
        auto obs = observation_manager->compute();
        auto action = alg->act(obs);
        action_manager->process_action(action);
    }

    float step_dt;
    
    YAML::Node cfg;

    std::unique_ptr<ObservationManager> observation_manager;
    std::unique_ptr<ActionManager> action_manager;
    std::shared_ptr<Articulation> robot;
    std::unique_ptr<Algorithms> alg;
    long episode_length = 0;
    float global_phase = 0.0f;
    std::vector<float> hand_goal; //set by buttons now; VIVE/MPC later  
    std::vector<float> hand_target; //what the policy sees, glides towards hand_goal
    std::vector<float> hand_goal_quat;   // 8 numbers: left w x y z, then right w x y z
    std::vector<float> hand_target_quat; // 8 numbers; rotates toward hand_goal_quat

    // CoopNMPC state: commands from the coordinator (g1_coop_nmpc) instead of the gamepad.
    // State_RLBase fills these before every env->step(). While external_cmd is true,
    // velocity_commands returns external_vel, and hand_pose_command ignores the buttons,
    // takes its goal from external_hand_goal(_quat) (empty = keep the current goal) and
    // glides with the external_* speed limits.
    bool external_cmd = false;
    std::vector<float> external_vel = {0.0f, 0.0f, 0.0f};   // vx, vy, wz
    std::vector<float> external_hand_goal;        // 6 numbers like hand_goal, or empty
    std::vector<float> external_hand_goal_quat;   // 8 numbers like hand_goal_quat, or empty
    float external_hand_max_speed = 0.1f;         // [m/s]
    float external_hand_max_angular_speed = 0.25f; // [rad/s]

    // Measured palms from forward kinematics (joint angles + IMU), filled by the hand_pose_error
    // observation every policy step: heading frame, z from the floor (the frame of the hand
    // targets). Empty until the first step. CoopNMPC sends them to the coordinator.
    std::vector<float> palm_meas_pos;   // 6 numbers: L xyz, R xyz [m]
    std::vector<float> palm_meas_quat;  // 8 numbers: L w x y z, R w x y z
    std::vector<float> torso_meas_pos;  // 3 numbers: torso_link origin in the PELVIS frame [m] (forward kinematics)
    std::vector<float> torso_meas_quat; // 4 numbers: w x y z, torso_link in the pelvis frame

};

};