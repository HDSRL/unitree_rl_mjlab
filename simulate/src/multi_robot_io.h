// Two-robot simulator <-> shared memory. SIM ONLY (on hardware the real robots replace this).
// For each robot (name prefix a_ / b_ in scene_two_g1_27dof.xml) it:
//   - finds its 29 motors and their sensors by name, in SDK motor order
//   - before each physics step: motor torque = tau + kp (q_cmd - q) + kd (dq_cmd - dq)   (same as G1Bridge)
//   - after each physics step: writes joint states and IMU to shared memory
// SharedGamepad (below) reads the one gamepad and gives it to both robots, same command for both.
// Two G1s + box (scene_two_g1_coop.xml): after each step it also writes the ground-truth
// pelvis, palm and box poses ("sim mocap" for g1_coop_nmpc), and on a grasp request it
// welds the palms to the box (MuJoCo weld equalities, defined inactive in the scene).
#pragma once

#include <mujoco/mujoco.h>

#include <cmath>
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
    int wrist_body[2];                       // left, right wrist_yaw_link; palm = wrist + (0.08 0 0)
};

// The payload box of scene_two_g1_coop.xml (all -1 when the scene has no box).
struct SimBoxIndex
{
    int body = -1;
    int qpos_adr = -1;
    int stand_eq = -1;                       // weld box -> world, active until the grasp
    SimBoxIndex()                            // no weld / tape found yet: -1 (the scene may have no box)
    {
        for (int h = 0; h < SIM_NUM_HANDS; h++) { grasp_eq[h] = -1; tape_eq[h] = -1; }
    }
    int grasp_eq[SIM_NUM_HANDS];      // palm -> box welds, NMPC hand order 1L 1R 2L 2R
                                             // (all -1 when the box only rests on the palms)
    int tape_eq[SIM_NUM_HANDS];       // tape: soft welds stuck where the hands are at the grasp
    double tape_limit = 0.0;                 // tape tears above this force [N] (scene numeric tape_limit_N)
};

class MultiRobotIO
{
public:
    MultiRobotIO(const mjModel* m) : m_(m)
    {
        const char* prefixes[3] = {"a_", "b_", "c_"};   // the first SIM_MAX_G1 are used
        for (int r = 0; r < SIM_MAX_G1; r++) {
            robots_[r] = findRobot(m, prefixes[r]);
        }
        findBox(m);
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

    // After mj_step: ground-truth poses of pelvises, palms and box ("sim mocap").
    void writeWorld(const mjData* d)
    {
        simWorldIPC w{};
        for (int r = 0; r < SIM_MAX_G1; r++) {
            const SimRobotIndex& R = robots_[r];
            const double* q = d->qpos + R.base_qpos_adr;    // free joint: x y z, qw qx qy qz
            const double* v = d->qvel + R.base_qvel_adr;    // linear (world frame), angular (body frame)
            for (int k = 0; k < 3; k++) w.pelvis_pos[r][k] = q[k];
            for (int k = 0; k < 4; k++) w.pelvis_quat[r][k] = q[3 + k];
            for (int k = 0; k < 3; k++) w.pelvis_linvel[r][k] = v[k];
            mju_rotVecQuat(w.pelvis_angvel[r], v + 3, q + 3);  // body -> world frame
            for (int k = 0; k < 3; k++) w.torso_pos[r][k] = d->xpos[3 * R.torso_body + k];
            for (int k = 0; k < 4; k++) w.torso_quat[r][k] = d->xquat[4 * R.torso_body + k];
            for (int s = 0; s < 2; s++) {
                const int h = 2 * r + s;                     // 0 A-left, 1 A-right, 2 B-left, 3 B-right
                const int b = R.wrist_body[s];
                // Palm = the policy's palm site (g1_27dof.xml): 0.08 m along the wrist link's x, same rotation.
                const double offset[3] = {0.08, 0.0, 0.0};
                double rotated[3];
                mju_mulMatVec3(rotated, d->xmat + 9 * b, offset);
                for (int k = 0; k < 3; k++) w.palm_pos[h][k] = d->xpos[3 * b + k] + rotated[k];
                for (int k = 0; k < 4; k++) w.palm_quat[h][k] = d->xquat[4 * b + k];
            }
        }
        w.has_box = box_.body >= 0 ? 1 : 0;
        w.box_quat[0] = 1.0;
        if (box_.body >= 0) {
            for (int k = 0; k < 3; k++) w.box_pos[k] = d->qpos[box_.qpos_adr + k];
            for (int k = 0; k < 4; k++) w.box_quat[k] = d->qpos[box_.qpos_adr + 3 + k];
        }
        w.grasp_active = grasp_active_ ? 1 : 0;
        w.grasp_welds = box_.grasp_eq[0] >= 0 ? 1 : 0;
        if (box_.body >= 0) contactForces(m_, d, w);
        for (int h = 0; h < SIM_NUM_HANDS; h++) {
            w.tape_force[h] = tape_force_[h];
            w.tape_broken[h] = tape_broken_[h] ? 1 : 0;
        }
        w.sim_time = d->time;
        ipc_sim_multi_g1::writeWorld(w);
    }

    // Contact forces on the box: from each hand (any geom of its wrist_yaw_link: the rubber
    // hand and the wrist) and from everything else. Normal and tangential parts, summed per hand.
    void contactForces(const mjModel* m, const mjData* d, simWorldIPC& w) const
    {
        for (int i = 0; i < d->ncon; i++) {
            const mjContact& c = d->contact[i];
            const int b1 = m->geom_bodyid[c.geom1];
            const int b2 = m->geom_bodyid[c.geom2];
            if (b1 != box_.body && b2 != box_.body) continue;
            const int other = (b1 == box_.body) ? b2 : b1;
            mjtNum f[6];
            mj_contactForce(m, d, i, f);         // in the contact frame: f[0] normal, f[1..2] tangential
            int hand = -1;
            for (int r = 0; r < SIM_MAX_G1; r++)
                for (int s = 0; s < 2; s++)
                    if (robots_[r].wrist_body[s] == other) hand = 2 * r + s;
            if (hand >= 0) {
                w.hand_fn[hand] += f[0];
                w.hand_ft[hand] += std::sqrt(f[1] * f[1] + f[2] * f[2]);
            } else {
                w.other_fn += f[0];
            }
        }
    }

    // Grasp request from the coordinator: weld the four palms to the box, release its stand.
    // Each weld pulls a palm frame onto its grasp frame on the box (the rigid grasp
    // p = po + Ro r, R = Ro Q of the NMPC model).
    // Without grasp welds (box resting on the palms): only release the stand.
    // Tape: stick each hand to the box where it is now (the weld's relative pose is set from the
    // current poses, so nothing snaps), then release the stand.
    void applyGraspRequest(mjModel* m, mjData* d, const simRequestIPC& req)
    {
        if (box_.body < 0 || !req.grasp_request || grasp_active_) return;
        const bool welds = box_.grasp_eq[0] >= 0;
        if (welds) {
            for (int h = 0; h < SIM_NUM_HANDS; h++) d->eq_active[box_.grasp_eq[h]] = 1;
        }
        if (box_.tape_eq[0] >= 0) {
            for (int h = 0; h < SIM_NUM_HANDS; h++) {
                stickTape(m, d, h);
                d->eq_active[box_.tape_eq[h]] = 1;
            }
            std::cout << "[sim] tape on all " << SIM_NUM_HANDS << " hands (tears above " << box_.tape_limit << " N)" << std::endl;
        }
        d->eq_active[box_.stand_eq] = 0;
        grasp_active_ = true;
        std::cout << "[sim] t = " << d->time << (welds ? " s: palms welded to the box, stand released"
                                                       : " s: stand released, the box rests on the palms") << std::endl;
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
        R.wrist_body[0] = idOrDie(m, mjOBJ_BODY, p + "left_wrist_yaw_link");
        R.wrist_body[1] = idOrDie(m, mjOBJ_BODY, p + "right_wrist_yaw_link");
        return R;
    }

public:
    // Tape tears when its force stays above the limit for 10 ms (5 steps of 2 ms). Call after mj_step.
    void checkTape(const mjModel* m, mjData* d)
    {
        if (box_.tape_eq[0] < 0 || !grasp_active_) return;
        for (int h = 0; h < SIM_NUM_HANDS; h++) {
            if (tape_broken_[h]) continue;
            const int eq = box_.tape_eq[h];
            // The weld's constraint rows: 3 translational, then 3 rotational. Force = the first 3.
            double f2 = 0.0;
            int k = 0;
            for (int i = 0; i < d->nefc; i++) {
                if (d->efc_type[i] == mjCNSTR_EQUALITY && d->efc_id[i] == eq) {
                    if (k < 3) f2 += d->efc_force[i] * d->efc_force[i];
                    k++;
                }
            }
            tape_force_[h] = std::sqrt(f2);
            tape_over_[h] = (tape_force_[h] > box_.tape_limit) ? tape_over_[h] + 1 : 0;
            if (tape_over_[h] >= 5) {
                d->eq_active[eq] = 0;
                tape_broken_[h] = true;
                tape_force_[h] = 0.0;
                std::cout << "[sim] t = " << d->time << " s: tape of hand " << h << " TORE" << std::endl;
            }
        }
        (void)m;
    }

private:
    // Weld point = the palm point (0.08 0 0 on the wrist link); its place on the box and the
    // box orientation seen from the wrist are taken from the current poses (MuJoCo weld data:
    // [0:3] point on body2 = box, [3:6] point on body1 = wrist, [6:10] box orientation in the wrist frame).
    void stickTape(mjModel* m, const mjData* d, int h)
    {
        const int eq = box_.tape_eq[h];
        const int b1 = m->eq_obj1id[eq];
        const int b2 = m->eq_obj2id[eq];
        mjtNum* data = m->eq_data + mjNEQDATA * eq;
        const mjtNum offset[3] = {0.08, 0.0, 0.0};
        mjtNum palm[3], rel[3], local[3];
        mju_mulMatVec3(palm, d->xmat + 9 * b1, offset);
        for (int k = 0; k < 3; k++) palm[k] += d->xpos[3 * b1 + k];
        for (int k = 0; k < 3; k++) rel[k] = palm[k] - d->xpos[3 * b2 + k];
        mju_mulMatTVec3(local, d->xmat + 9 * b2, rel);
        mjtNum q1inv[4];
        mju_negQuat(q1inv, d->xquat + 4 * b1);
        for (int k = 0; k < 3; k++) {
            data[k] = local[k];
            data[3 + k] = offset[k];
        }
        mju_mulQuat(data + 6, q1inv, d->xquat + 4 * b2);
    }

    // The box is optional: scene_two_g1_27dof.xml has none.
    void findBox(const mjModel* m)
    {
        box_.body = mj_name2id(m, mjOBJ_BODY, "payload");
        if (box_.body < 0) return;
        box_.qpos_adr = m->jnt_qposadr[m->body_jntadr[box_.body]];
        box_.stand_eq = idOrDie(m, mjOBJ_EQUALITY, "payload_stand");
        // Grasp welds are optional: a scene without them lets the box rest on the palms.
        // grasp_1L, grasp_1R, grasp_2L, ... and tape_1L, ...: robot r + 1, side L / R (hand h = 2 r + side)
        for (int h = 0; h < SIM_NUM_HANDS; h++) {
            const std::string suffix = std::to_string(h / 2 + 1) + (h % 2 == 0 ? "L" : "R");
            box_.grasp_eq[h] = mj_name2id(m, mjOBJ_EQUALITY, ("grasp_" + suffix).c_str());
            box_.tape_eq[h] = mj_name2id(m, mjOBJ_EQUALITY, ("tape_" + suffix).c_str());
        }
        const int lim = mj_name2id(m, mjOBJ_NUMERIC, "tape_limit_N");
        box_.tape_limit = (lim >= 0) ? m->numeric_data[m->numeric_adr[lim]] : 1e9;
        if (box_.tape_eq[0] >= 0) std::cout << "[sim] tape welds found, limit " << box_.tape_limit << " N" << std::endl;
        std::cout << "[sim] payload box found (" << (box_.grasp_eq[0] >= 0 ? "welded grasp" : "resting on the palms")
                  << "): on its stand until the coordinator asks for the grasp" << std::endl;
    }

    SimBoxIndex box_;
    bool grasp_active_ = false;
    const mjModel* m_;                       // the model, for contact forces in writeWorld()
    double tape_force_[SIM_NUM_HANDS] = {};
    int tape_over_[SIM_NUM_HANDS] = {};        // consecutive steps above the limit
    bool tape_broken_[SIM_NUM_HANDS] = {};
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
        // A test script drives the buttons: leave the joystick slots to it.
        simRequestIPC req{};
        ipc_sim_multi_g1::readRequest(req);
        if (req.joystick_override) return;
        simJoystickIPC js{};
        js.back = joystick_->back(); js.start = joystick_->start();
        js.LB = joystick_->LB(); js.RB = joystick_->RB();
        js.A = joystick_->A(); js.B = joystick_->B(); js.X = joystick_->X(); js.Y = joystick_->Y();
        js.up = joystick_->up(); js.down = joystick_->down(); js.left = joystick_->left(); js.right = joystick_->right();
        // LT/RT are Axis objects (smoothed float 0..1), not buttons: send their pressed flag
        // (value > 0.5). Storing the float in the int field would truncate 0.99 to 0.
        js.LT = joystick_->LT.pressed; js.RT = joystick_->RT.pressed;
        js.lx = joystick_->lx(); js.ly = joystick_->ly(); js.rx = joystick_->rx(); js.ry = joystick_->ry();
        for (int r = 0; r < SIM_MAX_G1; r++) ipc_sim_multi_g1::writeJoystick(r, js);   // every robot: same command
    }

private:
    std::shared_ptr<unitree::common::UnitreeJoystick> joystick_ = nullptr;
};
