#include "FSM/State_RLBase.h"
#include "unitree_articulation.h"
#include "isaaclab/envs/mdp/observations/observations.h"
#include "hand_observations.hpp"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#include "IPC_coop_nmpc.hpp"
#include <unordered_map>
#include <stdexcept>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <array>
#include <mutex>
#include <cmath>
#include <limits>
namespace isaaclab
{
// keyboard velocity commands example
// change "velocity_commands" observation name in policy deploy.yaml to "keyboard_velocity_commands"
REGISTER_OBSERVATION(keyboard_velocity_commands)
{
    std::string key = FSMState::keyboard->key();
    static auto cfg = env->cfg["commands"]["base_velocity"]["ranges"];

    static std::unordered_map<std::string, std::vector<float>> key_commands = {
        {"w", {1.0f, 0.0f, 0.0f}},
        {"s", {-1.0f, 0.0f, 0.0f}},
        {"a", {0.0f, 1.0f, 0.0f}},
        {"d", {0.0f, -1.0f, 0.0f}},
        {"q", {0.0f, 0.0f, 1.0f}},
        {"e", {0.0f, 0.0f, -1.0f}}
    };
    std::vector<float> cmd = {0.0f, 0.0f, 0.0f};
    if (key_commands.find(key) != key_commands.end())
    {
        cmd = key_commands[key];
    }
    return cmd;
}

}

State_RLBase::State_RLBase(int state_mode, std::string state_string)
: FSMState(state_mode, state_string) 
{
    auto cfg = param::config["FSM"][state_string];
    // Data logging is optional and configured separately for each FSM state.
    // Mimic, for example, has no data_log block and will leave logging disabled.
    const auto data_log_cfg = cfg["data_log"];

    if (data_log_cfg && data_log_cfg["enabled"].as<bool>()) {
        data_log_enabled_ = true;
        data_log_output_dir_ =
            data_log_cfg["output_dir"].as<std::string>();
        // Keep log placement independent of the terminal's current directory.
        // param::proj_dir is deploy/robots/g1 at runtime.
        if (data_log_output_dir_.is_relative()) {
            data_log_output_dir_ = param::proj_dir / data_log_output_dir_;
        }
    }
    auto policy_dir = param::parser_policy_dir(cfg["policy_dir"].as<std::string>());

    env = std::make_unique<isaaclab::ManagerBasedRLEnv>(
        YAML::LoadFile(policy_dir / "params" / "deploy.yaml"),
        std::make_shared<unitree::BaseArticulation<LowState_t::SharedPtr>>(FSMState::lowstate)
    );
    env->alg = std::make_unique<isaaclab::OrtRunner>(policy_dir / "exported" / "policy.onnx");
    //Check for Per-joint pos/vel/torque limits -> Passive
    const auto safety_cfg = cfg["safety"];
    if (safety_cfg && safety_cfg["enabled"].as<bool>()) {
        safety_q_min_ = safety_cfg["q_min"].as<std::vector<float>>();
        safety_q_max_ = safety_cfg["q_max"].as<std::vector<float>>();
        safety_dq_max_ = safety_cfg["dq_max"].as<std::vector<float>>();
        safety_tau_max_ = safety_cfg["tau_max"].as<std::vector<float>>();
        safety_tau_debounce_ticks_ = safety_cfg["tau_debounce_ms"].as<int>();
        // Compare cosines so the 1 kHz check needs no acos.
        safety_min_cos_tilt_ =
            std::cos(safety_cfg["max_tilt_deg"].as<float>() * static_cast<float>(M_PI) / 180.0f);


        // A short table would silently leave joints unchecked; fail before the robot moves.
        // Limits are per physical motor (SDK order), independent of the policy.
        constexpr std::size_t kNumMotors = 29;  // G1 motor slots
        if (safety_q_min_.size() != kNumMotors || safety_q_max_.size() != kNumMotors ||
            safety_dq_max_.size() != kNumMotors || safety_tau_max_.size() != kNumMotors) {
            throw std::runtime_error("safety: each limit array needs one entry per motor (29)");
        }


        // Front of the list: a limit violation must win over any joystick transition.
        registered_checks.emplace(
            registered_checks.begin(),
            [this]() -> bool { return safety_limits_exceeded(); },
            FSMStringMap.right.at("Passive"));
        spdlog::info("Safety limits enabled for {}", state_string);
    } else {
        spdlog::warn("Safety limits DISABLED for {}", state_string);
    }

    //check for policy control enable or disable
    policy_control_enabled_ = cfg["policy_control_enabled"].as<bool>();
    // Entry blend length in policy steps; CtrlFSM runs at 1 kHz (1 tick = 1 ms).
    if (cfg["entry_blend_steps"]) {
        const float blend_s = cfg["entry_blend_steps"].as<int>() * env->step_dt;
        blend_total_ticks_ = static_cast<int>(std::lround(blend_s * 1000.0f));
    }
    spdlog::info("Entry blend: {} ms", blend_total_ticks_);

    // CoopNMPC: velocity and palm commands from the coordinator (g1_coop_nmpc) through
    // shared memory instead of the gamepad. Only states with a coop_nmpc block use it.
    const auto coop_cfg = cfg["coop_nmpc"];
    if (coop_cfg && coop_cfg["enabled"].as<bool>()) {
        coop_enabled_ = true;
        coop_cmd_timeout_s_ = coop_cfg["cmd_timeout_s"].as<double>();
        coop_approach_speed_ = coop_cfg["approach_hand_speed"].as<float>();
        coop_approach_angular_speed_ = coop_cfg["approach_hand_angular_speed"].as<float>();
        coop_run_speed_ = coop_cfg["run_hand_speed"].as<float>();
        coop_run_angular_speed_ = coop_cfg["run_hand_angular_speed"].as<float>();
        // Same button language as the FSM transitions, e.g. "RB + A.on_pressed".
        unitree::common::dsl::Parser parser(coop_cfg["go_button"].as<std::string>());
        auto ast = parser.Parse();
        coop_go_check_ = unitree::common::dsl::Compile(*ast);
        // a, b (, c in a 3-robot build): coordinator slot 0, 1 (, 2)
        if (param::robot_name.size() == 1 && param::robot_name[0] >= 'a' && param::robot_name[0] < 'a' + COOP_MAX_G1) {
            coop_robot_ = param::robot_name[0] - 'a';
        } else {
            spdlog::warn("{}: needs g1_ctrl --robot a|b; without it this state only stands still", state_string);
        }
        spdlog::info("{}: commands from g1_coop_nmpc (robot slot {}), start button '{}'",
                     state_string, coop_robot_, coop_cfg["go_button"].as<std::string>());
    }

    this->registered_checks.emplace_back(
        std::make_pair(
            [&]()->bool{ return isaaclab::mdp::bad_orientation(env.get(), 1.0); },
            FSMStringMap.right.at("Passive")
        )
    );
}

void State_RLBase::run()
{
    // CoopNMPC start button. .on_pressed lasts one 1 kHz tick, so check it here (FSM thread);
    // the policy thread passes it on to the coordinator.
    if (coop_enabled_ && coop_go_check_ && coop_go_check_(lowstate->joystick)) {
        if (!coop_go_pressed_) {
            spdlog::info("CoopNMPC: start pressed");
        }
        coop_go_pressed_ = true;
    }
    if(!policy_control_enabled_) {
        return;
    }
    auto action = env->action_manager->processed_actions();
    // Entry blend: alpha rises from 0 to 1 over blend_total_ticks_ FSM ticks.
    float alpha = 1.0f;
    if (blend_ticks_ < blend_total_ticks_) {
        alpha = static_cast<float>(blend_ticks_) / static_cast<float>(blend_total_ticks_);
        ++blend_ticks_;
    }
    const auto& ids = env->robot->data.joint_ids_map;
    for (std::size_t i = 0; i < ids.size(); ++i) {
        const float q_target = blend_start_q_[i] + alpha * (action[i] - blend_start_q_[i]);
        lowcmd->msg_.motor_cmd()[static_cast<int>(ids[i])].q() = q_target;
    }

}

void State_RLBase::open_data_log()
{
    // Logging is optional. Disabled states, such as Mimic, do nothing here.
    if (!data_log_enabled_) {
        return;
    }

    try {
        std::filesystem::create_directories(data_log_output_dir_);

        // Human-readable timestamp makes each Velocity run a separate file.
        const auto wall_time = std::chrono::system_clock::now();
        const std::time_t time_value =
            std::chrono::system_clock::to_time_t(wall_time);

        std::tm local_time{};
        localtime_r(&time_value, &local_time);

        std::ostringstream filename;
        // CoopNMPC logs get their own prefix so they are easy to find.
        filename << (coop_enabled_ ? "coop_" : "velocity_")
                 << std::put_time(&local_time, "%Y-%m-%d_%H-%M-%S");
        // Multi-robot runs: add the robot name. One gamepad switches both robots
        // into Velocity in the same second, so the timestamp alone would collide.
        if (!param::robot_name.empty()) {
            filename << "_" << param::robot_name;
        }
        filename << ".csv";

        const auto csv_path = data_log_output_dir_ / filename.str();
        data_log_file_.open(csv_path);

        // Logging failure must not prevent the controller from running.
        if (!data_log_file_) {
            spdlog::error(
                "Could not open data-log file: {}", csv_path.string());
            data_log_enabled_ = false;
            return;
        }

        // Shared names match the evaluation rollout.parquet schema where
        // equivalent signals exist. Extra deployment-only fields follow them.
        data_log_file_
            << "timestep,sequence,"
            << "command_vx,command_vy,command_yaw_rate,"
            << "root_com_ang_vel_b_x,"
            << "root_com_ang_vel_b_y,"
            << "root_com_ang_vel_b_z,"
            << "imu_quat_w,imu_quat_x,imu_quat_y,imu_quat_z,"
            << "joystick_lx,joystick_ly,joystick_rx";

        const auto joint_count = env->robot->data.joint_ids_map.size();

        // These names are identical to the evaluation joint-state columns.
        for (std::size_t index = 0; index < joint_count; ++index) {
            data_log_file_ << ",joint_pos_" << index;
        }
        for (std::size_t index = 0; index < joint_count; ++index) {
            data_log_file_ << ",joint_vel_" << index;
        }

        // Keep the hardware/simulator torque-estimate name explicit.
        for (std::size_t index = 0; index < joint_count; ++index) {
            data_log_file_ << ",joint_tau_est_" << index;
        }

        // Deployment-only: this is the processed position target sent to the robot.
        for (std::size_t index = 0; index < joint_count; ++index) {
            data_log_file_ << ",target_joint_pos_" << index;
        }

        // Hand command in the heading frame [m]. goal = what the button asked for,
        // target = what the policy saw this step (glides toward goal). Needed to
        // measure palm tracking error offline. Always 12 columns, so CSVs from
        // every policy (even ones without hands) have the same layout.
        for (const char* kind : {"hand_goal", "hand_target"}) {
            for (const char* name : {"Lx", "Ly", "Lz", "Rx", "Ry", "Rz"}) {
                data_log_file_ << ',' << kind << '_' << name;
            }
        }

        // Hand orientation command (w x y z per hand), same goal/target meaning.
        // Needed to measure palm orientation error offline.
        for (const char* kind : {"hand_goal_quat", "hand_target_quat"}) {
            for (const char* name : {"Lw", "Lx", "Ly", "Lz", "Rw", "Rx", "Ry", "Rz"}) {
                data_log_file_ << ',' << kind << '_' << name;
            }
        }



        data_log_file_ << '\n';

        // steady_clock is monotonic, so it is correct for timing plots.
        data_log_start_time_ = std::chrono::steady_clock::now();
        data_log_sequence_ = 0;

        spdlog::info("Velocity data log: {}", csv_path.string());
    }
    catch (const std::exception& error) {
        // Disk/path issues are diagnostic only; never stop control for logging.
        spdlog::error("Could not start Velocity data log: {}", error.what());
        data_log_enabled_ = false;
    }
}

void State_RLBase::write_data_log_sample()
{
    // Logging is optional and must never interfere with the policy itself.
    if (!data_log_enabled_ || !data_log_file_.is_open()) {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    const double timestep =
        std::chrono::duration<double>(now - data_log_start_time_).count();

    const auto joint_count = env->robot->data.joint_ids_map.size();

    // These are the processed position targets that State_RLBase::run()
    // publishes as LowCmd motor q targets.
    const auto target_joint_pos =
        env->action_manager->processed_actions();

    std::array<float, 4> imu_quat{};
    std::array<float, 3> root_ang_vel_b{};
    std::vector<float> joint_pos(joint_count);
    std::vector<float> joint_vel(joint_count);
    std::vector<float> joint_tau_est(joint_count);

    float joystick_lx = 0.0f;
    float joystick_ly = 0.0f;
    float joystick_rx = 0.0f;

    {
        // Take q, dq, tau_est, IMU, and joystick from one LowState snapshot.
        std::lock_guard<std::mutex> lock(FSMState::lowstate->mutex_);

        const auto& imu = FSMState::lowstate->msg_.imu_state();

        for (std::size_t axis = 0; axis < 4; ++axis) {
            imu_quat[axis] = imu.quaternion()[axis];
        }

        for (std::size_t axis = 0; axis < 3; ++axis) {
            root_ang_vel_b[axis] = imu.gyroscope()[axis];
        }

        joystick_lx = FSMState::lowstate->joystick.lx();
        joystick_ly = FSMState::lowstate->joystick.ly();
        joystick_rx = FSMState::lowstate->joystick.rx();

        const auto& motor_state = FSMState::lowstate->msg_.motor_state();

        for (std::size_t index = 0; index < joint_count; ++index) {
            const auto motor_id = static_cast<std::size_t>(
                env->robot->data.joint_ids_map[index]);

            joint_pos[index] = motor_state[motor_id].q();
            joint_vel[index] = motor_state[motor_id].dq();
            joint_tau_est[index] = motor_state[motor_id].tau_est();
        }
    }

    // This is intentionally the same mapping as velocity_commands() in
    // observations.h, using the exact joystick snapshot recorded above.
    const auto ranges = env->cfg["commands"]["base_velocity"]["ranges"];

    // Raw command before the clamp: the sticks, or in CoopNMPC the coordinator's command.
    float raw_vx = joystick_ly;
    float raw_vy = -joystick_lx;
    float raw_wz = -joystick_rx;
    if (env->external_cmd) {
        raw_vx = env->external_vel[0];
        raw_vy = env->external_vel[1];
        raw_wz = env->external_vel[2];
    }

    const float command_vx = std::clamp(
        raw_vx,
        ranges["lin_vel_x"][0].as<float>(),
        ranges["lin_vel_x"][1].as<float>());

    const float command_vy = std::clamp(
        raw_vy,
        ranges["lin_vel_y"][0].as<float>(),
        ranges["lin_vel_y"][1].as<float>());

    const float command_yaw_rate = std::clamp(
        raw_wz,
        ranges["ang_vel_z"][0].as<float>(),
        ranges["ang_vel_z"][1].as<float>());

    data_log_file_ << std::setprecision(9)
                   << timestep << ','
                   << data_log_sequence_++ << ','
                   << command_vx << ','
                   << command_vy << ','
                   << command_yaw_rate;

    for (const float value : root_ang_vel_b) {
        data_log_file_ << ',' << value;
    }

    for (const float value : imu_quat) {
        data_log_file_ << ',' << value;
    }

    data_log_file_ << ','
                   << joystick_lx << ','
                   << joystick_ly << ','
                   << joystick_rx;

    for (const float value : joint_pos) {
        data_log_file_ << ',' << value;
    }
    
    for (const float value : joint_vel) {
        data_log_file_ << ',' << value;
    }

    for (const float value : joint_tau_est) {
        data_log_file_ << ',' << value;
    }

    for (const float value : target_joint_pos) {
        data_log_file_ << ',' << value;
    }

    // Policies without hand_command leave these vectors empty: write NaN
    // ("no data") instead of skipping, so columns never shift.
    // Safe to read here: this runs in the policy thread right after env->step(),
    // the same thread that updates hand_target, so there is no data race.
    for (const auto* vec : {&env->hand_goal, &env->hand_target}) {
        for (std::size_t i = 0; i < 6; ++i) {
            data_log_file_ << ','
                           << (i < vec->size() ? (*vec)[i] : std::numeric_limits<float>::quiet_NaN());
        }
    }

    // Same for the orientation command: 8 numbers, NaN when the policy has none.
    for (const auto* vec : {&env->hand_goal_quat, &env->hand_target_quat}) {
        for (std::size_t i = 0; i < 8; ++i) {
            data_log_file_ << ','
                           << (i < vec->size() ? (*vec)[i] : std::numeric_limits<float>::quiet_NaN());
        }
    }




    data_log_file_ << '\n';
}

void State_RLBase::close_data_log()
{
    if (!data_log_file_.is_open()) {
        return;
    }

    // Flush only while leaving Velocity, never in the policy loop.
    data_log_file_.flush();
    data_log_file_.close();
    spdlog::info("Velocity data log closed.");
}

bool State_RLBase::safety_limits_exceeded()
{
    // Read the freshest LowState (1 kHz), not env->robot->data (50 Hz, policy thread).
    std::lock_guard<std::mutex> lock(FSMState::lowstate->mutex_);
    const auto& motor_state = FSMState::lowstate->msg_.motor_state();

    int tau_motor = -1;
    for (std::size_t m = 0; m < safety_q_min_.size(); ++m) {
        const float q = motor_state[m].q();
        const float dq = motor_state[m].dq();
        const float tau = motor_state[m].tau_est();

        // Written as !(inside) so a NaN reading also counts as a violation.
        if (!(q >= safety_q_min_[m] && q <= safety_q_max_[m])) {
            spdlog::critical("SAFETY: motor {} position {:.3f} outside [{:.3f}, {:.3f}] -> Passive",
                             m, q, safety_q_min_[m], safety_q_max_[m]);
            return true;
        }
        if (!(std::fabs(dq) <= safety_dq_max_[m])) {
            spdlog::critical("SAFETY: motor {} velocity {:.2f} exceeds {:.2f} rad/s -> Passive",
                             m, dq, safety_dq_max_[m]);
            return true;
        }
        if (tau_motor < 0 && !(std::fabs(tau) <= safety_tau_max_[m])) {
            tau_motor = static_cast<int>(m);
        }
    }

    // Tilt from vertical, from the IMU quaternion (w, x, y, z): cos(tilt) = 1 - 2(x^2 + y^2) / |q|^2.
    // A reading that is not a rotation (length far from 1, e.g. all zeros: it would read "upright")
    // is a sensor fault: trips after the same debounce as the torque, so one glitch does not.
    const auto& quat = FSMState::lowstate->msg_.imu_state().quaternion();
    const float n2 = quat[0] * quat[0] + quat[1] * quat[1] + quat[2] * quat[2] + quat[3] * quat[3];
    if (!(std::fabs(std::sqrt(n2) - 1.0f) <= 0.1f)) {
        if (++safety_imu_bad_count_ > safety_tau_debounce_ticks_) {
            spdlog::critical("SAFETY: IMU quaternion invalid (length {:.3f}) -> Passive", std::sqrt(n2));
            return true;
        }
    } else {
        safety_imu_bad_count_ = 0;
        const float cos_tilt = 1.0f - 2.0f * (quat[1] * quat[1] + quat[2] * quat[2]) / n2;
        if (!(cos_tilt >= safety_min_cos_tilt_)) {
            spdlog::critical("SAFETY: tilt {:.1f} deg exceeds limit -> Passive",
                             std::acos(std::clamp(cos_tilt, -1.0f, 1.0f)) * 180.0f / static_cast<float>(M_PI));
            return true;
        }
    }


    // Only sustained torque trips; single-tick spikes reset the count.
    safety_tau_over_count_ = (tau_motor >= 0) ? safety_tau_over_count_ + 1 : 0;
    if (safety_tau_over_count_ > safety_tau_debounce_ticks_) {
        spdlog::critical("SAFETY: motor {} torque {:.1f} over {:.1f} Nm for {} ms -> Passive",
                         tau_motor, motor_state[tau_motor].tau_est(),
                         safety_tau_max_[tau_motor], safety_tau_over_count_);
        return true;
    }
    return false;
}

// ---------------------------------------------------------------- CoopNMPC

void State_RLBase::coop_enter()
{
    // Start with "no command": stand still, hands keep their goal (the previous state's, when
    // entered from Velocity: hand_pose_command carries it over).
    env->external_cmd = true;
    env->external_vel = {0.0f, 0.0f, 0.0f};
    env->external_hand_goal.clear();
    env->external_hand_goal_quat.clear();
    env->external_hand_max_speed = coop_approach_speed_;
    env->external_hand_max_angular_speed = coop_approach_angular_speed_;
    coop_go_pressed_ = false;
    coop_last_phase_ = -1;
    coop_was_fresh_ = false;
    coop_stale_since_ = -1.0;
    coop_next_attach_try_ = 0.0;
    if (coop_robot_ < 0) {
        spdlog::error("CoopNMPC: no robot slot (start g1_ctrl with --robot a or b): standing still");
        return;
    }
    // Attach anew on every entry: a restarted coordinator makes a new block.
    ipc_coop_nmpc::closeCoopIPC();
    if (!ipc_coop_nmpc::initCoopIPC(false)) {
        spdlog::warn("CoopNMPC: coordinator g1_coop_nmpc is not running: standing still until it is");
    }
}

void State_RLBase::coop_update()
{
    const double now = ipc_coop_nmpc::coopNow();
    if (coop_robot_ < 0) {
        return;   // zero command from coop_enter()
    }

    // Hold: walking zero and the hand goal set to where the hand targets are now, so they stop at
    // once (an empty goal would keep the previous goal, and the targets would still glide to it).
    auto hold = [&]() {
        env->external_vel = {0.0f, 0.0f, 0.0f};
        if (env->hand_target.size() == 6 && env->hand_target_quat.size() == 8) {
            env->external_hand_goal = env->hand_target;
            env->external_hand_goal_quat = env->hand_target_quat;
        } else {
            env->external_hand_goal.clear();         // no target yet: keep the current goal
            env->external_hand_goal_quat.clear();
        }
    };

    // 1. Attach if needed, at most once per second.
    if (!ipc_coop_nmpc::attached()) {
        hold();
        if (now < coop_next_attach_try_) {
            return;
        }
        coop_next_attach_try_ = now + 1.0;
        if (!ipc_coop_nmpc::initCoopIPC(false)) {
            return;
        }
        spdlog::info("CoopNMPC: attached to the coordinator");
    }

    // 2. Tell the coordinator this robot is in CoopNMPC (and whether start was pressed).
    coopStatusIPC status{};
    status.in_coop_state = 1;
    status.go_request = coop_go_pressed_ ? 1 : 0;
    status.stamp = now;
    if (env->palm_meas_pos.size() == 6 && env->palm_meas_quat.size() == 8 &&
        env->torso_meas_pos.size() == 3 && env->torso_meas_quat.size() == 4) {  // from the last policy step
        status.palm_valid = 1;
        for (int i = 0; i < 6; i++) status.palm_pos[i] = env->palm_meas_pos[i];
        for (int i = 0; i < 8; i++) status.palm_quat[i] = env->palm_meas_quat[i];
        for (int i = 0; i < 3; i++) status.torso_pos[i] = env->torso_meas_pos[i];
        for (int i = 0; i < 4; i++) status.torso_quat[i] = env->torso_meas_quat[i];
    }
    ipc_coop_nmpc::writeStatus(coop_robot_, status);

    // 3. This robot's command, used only while fresh.
    coopCommandIPC cmd{};
    ipc_coop_nmpc::readCommand(coop_robot_, cmd);
    const bool fresh = cmd.seq > 0 && (now - cmd.stamp) < coop_cmd_timeout_s_;
    if (!fresh || cmd.phase == COOP_PHASE_WAIT) {
        hold();                                      // stand still, hands stop where they are
        if (!fresh) {
            if (coop_was_fresh_) {
                spdlog::warn("CoopNMPC: coordinator command is {:.2f} s old: standing still", now - cmd.stamp);
                coop_was_fresh_ = false;
            }
            // No news for 2 s: the coordinator may have restarted with a new block. Re-attach.
            if (coop_stale_since_ < 0.0) {
                coop_stale_since_ = now;
            } else if (now - coop_stale_since_ > 2.0) {
                ipc_coop_nmpc::closeCoopIPC();
                coop_stale_since_ = -1.0;
            }
        }
        return;
    }
    coop_stale_since_ = -1.0;
    coop_was_fresh_ = true;
    if (cmd.phase != coop_last_phase_) {
        const char* names[] = {"WAIT", "APPROACH", "RUN", "DONE"};
        spdlog::info("CoopNMPC: phase {}", (cmd.phase >= 0 && cmd.phase <= 3) ? names[cmd.phase] : "?");
        coop_last_phase_ = cmd.phase;
    }

    // 3b. Last check before the policy (whatever the coordinator does): every number finite, walking
    //     within 1 m/s and 1.5 rad/s, hand positions within 1 m of the pelvis, each hand rotation a
    //     unit quaternion. Else ignore the command: stand still, keep the current hand goal. (2026-12-11:
    //     an all-zero quaternion from the coordinator snapped a wrist at 18 rad/s on hardware.)
    {
        const char* bad = nullptr;
        for (int i = 0; i < 3 && !bad; i++)
            if (!std::isfinite(cmd.vel[i]) || std::fabs(cmd.vel[i]) > (i < 2 ? 1.0 : 1.5)) bad = "walking command";
        // hand positions: 1.0 m on hardware; 1.2 m in simulation (network lo), the coordinator's own limit there, so a
        // controller that lifts the box high (palm targets 1.0-1.1 m, inside the command monitor's 1.10 m palm box) is
        // not frozen by this check (ablations_ral, 2026-12-24: it froze robots in 11 CBF-QP runs)
        const double handPosMax = (param::network == "lo") ? 1.2 : 1.0;
        for (int i = 0; i < 6 && !bad; i++)
            if (!std::isfinite(cmd.hand_pos[i]) || std::fabs(cmd.hand_pos[i]) > handPosMax) bad = "hand position";
        for (int h = 0; h < 2 && !bad; h++) {
            double n2 = 0.0;
            for (int i = 0; i < 4; i++) n2 += cmd.hand_quat[4 * h + i] * cmd.hand_quat[4 * h + i];
            if (!std::isfinite(n2) || std::fabs(std::sqrt(n2) - 1.0) > 0.05) bad = "hand rotation (not a unit quaternion)";
        }
        if (bad) {
            hold();                                  // stand still, hands stop where they are
            if (now - coop_bad_cmd_print_ > 1.0) {
                spdlog::error("CoopNMPC: invalid command from the coordinator ({}): ignored, standing still, hands hold", bad);
                coop_bad_cmd_print_ = now;
            }
            return;
        }
    }

    // 4. Copy the command into env; the observations read it in env->step().
    for (int i = 0; i < 3; i++) {
        env->external_vel[i] = static_cast<float>(cmd.vel[i]);
    }
    env->external_hand_goal.assign(cmd.hand_pos, cmd.hand_pos + 6);     // double -> float
    env->external_hand_goal_quat.assign(cmd.hand_quat, cmd.hand_quat + 8);
    if (cmd.phase == COOP_PHASE_APPROACH) {
        env->external_hand_max_speed = coop_approach_speed_;
        env->external_hand_max_angular_speed = coop_approach_angular_speed_;
    } else {
        env->external_hand_max_speed = coop_run_speed_;
        env->external_hand_max_angular_speed = coop_run_angular_speed_;
    }
}

void State_RLBase::coop_exit()
{
    // Tell the coordinator this robot left CoopNMPC: it stops the other robot too.
    if (ipc_coop_nmpc::attached() && coop_robot_ >= 0) {
        coopStatusIPC status{};
        status.in_coop_state = 0;
        status.stamp = ipc_coop_nmpc::coopNow();
        ipc_coop_nmpc::writeStatus(coop_robot_, status);
    }
    ipc_coop_nmpc::closeCoopIPC();
    env->external_cmd = false;
    env->external_vel = {0.0f, 0.0f, 0.0f};
    env->external_hand_goal.clear();
    env->external_hand_goal_quat.clear();
}
