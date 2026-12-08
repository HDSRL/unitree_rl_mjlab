// Two-robot simulator <-> shared memory. SIM ONLY (on hardware the real robots replace this).
// For each robot (name prefix a_ / b_ in scene_two_g1_27dof.xml) it:
//   - finds its 29 motors and their sensors by name, in SDK motor order
//   - before each physics step: motor torque = tau + kp (q_cmd - q) + kd (dq_cmd - dq)   (same as G1Bridge)
//   - after each physics step: writes joint states and IMU to shared memory
// SharedGamepad (below) reads the one gamepad and gives it to both robots, same command for both.
#pragma once

#include <mujoco/mujoco.h>

#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "IPC_sim_structs_multi_g1.hpp"
#include "physics_joystick.h"
#include "param.h"

// The 29 G1 motors in SDK order (same order as the actuators in scene_g1_27dof.xml).
static const char* kG1MotorNames[SIM_G1_NUM_MOTOR] = {
    "left_hip_pitch", "left_hip_roll", "left_hip_yaw", "left_knee", "left_ankle_pitch", "left_ankle_roll",
    "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "right_knee", "right_ankle_pitch", "right_ankle_roll",
    "waist_yaw", "waist_roll", "waist_pitch",
    "left_shoulder_pitch", "left_shoulder_roll", "left_shoulder_yaw", "left_elbow",
    "left_wrist_roll", "left_wrist_pitch", "left_wrist_yaw",
    "right_shoulder_pitch", "right_shoulder_roll", "right_shoulder_yaw", "right_elbow",
    "right_wrist_roll", "right_wrist_pitch", "right_wrist_yaw"};

// Where one robot lives inside the MuJoCo model.
struct SimRobotIndex
{
    std::string prefix;                      // "a_" or "b_"
    int actuator[SIM_G1_NUM_MOTOR];          // index into d->ctrl
    int q_adr[SIM_G1_NUM_MOTOR];             // index into d->sensordata
    int dq_adr[SIM_G1_NUM_MOTOR];
    int tau_adr[SIM_G1_NUM_MOTOR];
    int imu_quat_adr, imu_gyro_adr, imu_acc_adr;
    int base_qpos_adr;                       // free joint: qpos[adr..adr+2] = base position
    int base_qvel_adr;
    int torso_body;                          // elastic band attaches here
};

class MultiRobotIO
{
public:
    MultiRobotIO(const mjModel* m)
    {
        const char* prefixes[SIM_MAX_G1] = {"a_", "b_"};
        for (int r = 0; r < SIM_MAX_G1; r++) {
            robots_[r] = findRobot(m, prefixes[r]);
        }
    }

    const SimRobotIndex& robot(int r) const { return robots_[r]; }

    // Before mj_step: PD torque for every motor of every robot, from its latest LowCmd.
    void applyCommands(const mjModel* m, mjData* d)
    {
        for (int r = 0; r < SIM_MAX_G1; r++) {
            simLowCmdIPC cmd{};
            ipc_sim_multi_g1::readLowCmd(r, cmd);
            const SimRobotIndex& R = robots_[r];
            for (int i = 0; i < SIM_G1_NUM_MOTOR; i++) {
                const double q = d->sensordata[R.q_adr[i]];
                const double dq = d->sensordata[R.dq_adr[i]];
                d->ctrl[R.actuator[i]] = cmd.tau[i] + cmd.kp[i] * (cmd.q[i] - q) + cmd.kd[i] * (cmd.dq[i] - dq);
            }
        }
        (void)m;
    }

    // After mj_step: joint states and IMU of every robot to shared memory.
    void writeSensors(const mjData* d)
    {
        for (int r = 0; r < SIM_MAX_G1; r++) {
            const SimRobotIndex& R = robots_[r];
            simSensorIPC s{};
            for (int i = 0; i < SIM_G1_NUM_MOTOR; i++) {
                s.q[i] = d->sensordata[R.q_adr[i]];
                s.dq[i] = d->sensordata[R.dq_adr[i]];
                s.tau_est[i] = d->sensordata[R.tau_adr[i]];
            }
            for (int k = 0; k < 4; k++) s.imu_quat[k] = d->sensordata[R.imu_quat_adr + k];
            for (int k = 0; k < 3; k++) {
                s.imu_gyro[k] = d->sensordata[R.imu_gyro_adr + k];
                s.imu_acc[k] = d->sensordata[R.imu_acc_adr + k];
            }
            s.sim_time = d->time;
            ipc_sim_multi_g1::writeSensor(r, s);
        }
    }

private:
    SimRobotIndex robots_[SIM_MAX_G1];

    static int idOrDie(const mjModel* m, int type, const std::string& name)
    {
        const int id = mj_name2id(m, type, name.c_str());
        if (id < 0) {
            std::cerr << "ERROR: '" << name << "' not found in the scene (is it scene_two_g1_27dof.xml?)" << std::endl;
            exit(EXIT_FAILURE);
        }
        return id;
    }

    static SimRobotIndex findRobot(const mjModel* m, const std::string& p)
    {
        SimRobotIndex R;
        R.prefix = p;
        for (int i = 0; i < SIM_G1_NUM_MOTOR; i++) {
            const std::string name = p + kG1MotorNames[i];
            R.actuator[i] = idOrDie(m, mjOBJ_ACTUATOR, name);
            R.q_adr[i] = m->sensor_adr[idOrDie(m, mjOBJ_SENSOR, name + "_pos")];
            R.dq_adr[i] = m->sensor_adr[idOrDie(m, mjOBJ_SENSOR, name + "_vel")];
            R.tau_adr[i] = m->sensor_adr[idOrDie(m, mjOBJ_SENSOR, name + "_torque")];
        }
        R.imu_quat_adr = m->sensor_adr[idOrDie(m, mjOBJ_SENSOR, p + "imu_quat")];
        R.imu_gyro_adr = m->sensor_adr[idOrDie(m, mjOBJ_SENSOR, p + "imu_gyro")];
        R.imu_acc_adr = m->sensor_adr[idOrDie(m, mjOBJ_SENSOR, p + "imu_acc")];
        const int pelvis = idOrDie(m, mjOBJ_BODY, p + "pelvis");
        const int free_joint = m->body_jntadr[pelvis];
        R.base_qpos_adr = m->jnt_qposadr[free_joint];
        R.base_qvel_adr = m->jnt_dofadr[free_joint];
        R.torso_body = idOrDie(m, mjOBJ_BODY, p + "torso_link");
        return R;
    }
};

// The one physical gamepad, given to both robots through shared memory.
class SharedGamepad
{
public:
    SharedGamepad()
    {
        if (param::config.use_joystick != 1) return;
        if (param::config.joystick_type == "xbox") {
            joystick_ = std::make_shared<XBoxJoystick>(param::config.joystick_device, param::config.joystick_bits);
        } else if (param::config.joystick_type == "switch") {
            joystick_ = std::make_shared<SwitchJoystick>(param::config.joystick_device, param::config.joystick_bits);
        } else {
            std::cerr << "Unsupported joystick type: " << param::config.joystick_type << std::endl;
            exit(EXIT_FAILURE);
        }
    }

    // One gamepad for both robots. Robot B faces robot A, so its forward (ly) and
    // sideways (lx) sticks are negated: the same stick moves both robots the same way
    // in the world. Turning (rx) and all buttons are the same for both.
    void update()
    {
        if (!joystick_) return;
        joystick_->update();
        simJoystickIPC js{};
        js.back = joystick_->back(); js.start = joystick_->start();
        js.LB = joystick_->LB(); js.RB = joystick_->RB();
        js.A = joystick_->A(); js.B = joystick_->B(); js.X = joystick_->X(); js.Y = joystick_->Y();
        js.up = joystick_->up(); js.down = joystick_->down(); js.left = joystick_->left(); js.right = joystick_->right();
        // LT/RT are Axis objects (smoothed float 0..1), not buttons: send their pressed flag
        // (value > 0.5). Storing the float in the int field would truncate 0.99 to 0.
        js.LT = joystick_->LT.pressed; js.RT = joystick_->RT.pressed;
        js.lx = joystick_->lx(); js.ly = joystick_->ly(); js.rx = joystick_->rx(); js.ry = joystick_->ry();
        ipc_sim_multi_g1::writeJoystick(0, js);   // robot A
        ipc_sim_multi_g1::writeJoystick(1, js);   // robot B: same command
    }

private:
    std::shared_ptr<unitree::common::UnitreeJoystick> joystick_ = nullptr;
};
