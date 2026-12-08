// One robot's DDS bridge for the two-robot simulator. SIM ONLY.
// It does what G1Bridge in unitree_sdk2_bridge.h does for the single-robot simulator,
// but reads the robot from shared memory instead of mjData:
//   shared memory (sensors, gamepad) -> DDS rt/lowstate, rt/wirelesscontroller
//   DDS rt/lowcmd                    -> shared memory (per-motor q, dq, kp, kd, tau)
// Start one per robot, inside that robot's network namespace:
//   sudo ip netns exec g1a sudo -u $USER ./g1_shm_bridge 0 lo
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/common/thread/recurrent_thread.hpp>
#include <unitree/dds_wrapper/robots/go2/go2.h>
#include <unitree/dds_wrapper/robots/g1/g1.h>
#include <unitree/idl/hg/BmsState_.hpp>
#include <unitree/idl/hg/IMUState_.hpp>

#include <csignal>
#include <cmath>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>

#include "IPC_sim_structs_multi_g1.hpp"

// The gamepad as the deploy expects it, but read from shared memory.
// The simulator already applied the gamepad's smoothing and dead zone, so here
// the axes are passed through unchanged (smooth = 1, deadzone = 0).
class ShmJoystick : public unitree::common::UnitreeJoystick
{
public:
    ShmJoystick(int robot) : unitree::common::UnitreeJoystick(), robot_(robot)
    {
        lx.smooth = 1.0; ly.smooth = 1.0; rx.smooth = 1.0; ry.smooth = 1.0;
        lx.deadzone = 0.0; ly.deadzone = 0.0; rx.deadzone = 0.0; ry.deadzone = 0.0;
    }

    void update() override
    {
        simJoystickIPC js{};
        ipc_sim_multi_g1::readJoystick(robot_, js);
        back(js.back);
        start(js.start);
        LB(js.LB);
        RB(js.RB);
        A(js.A);
        B(js.B);
        X(js.X);
        Y(js.Y);
        up(js.up);
        down(js.down);
        left(js.left);
        right(js.right);
        LT(js.LT);
        RT(js.RT);
        lx(js.lx);
        ly(js.ly);
        rx(js.rx);
        ry(js.ry);
    }

private:
    int robot_;
};

class G1ShmBridge
{
public:
    using LowCmd_t = unitree::robot::g1::subscription::LowCmd;
    using LowState_t = unitree::robot::g1::publisher::LowState;
    using WirelessController_t = unitree::robot::go2::publisher::WirelessController;
    using BmsState_t = unitree::robot::RealTimePublisher<unitree_hg::msg::dds_::BmsState_>;
    using IMUState_t = unitree::robot::RealTimePublisher<unitree_hg::msg::dds_::IMUState_>;

    G1ShmBridge(int robot) : robot_(robot)
    {
        joystick_ = std::make_shared<ShmJoystick>(robot);
        lowcmd_ = std::make_shared<LowCmd_t>("rt/lowcmd");
        lowstate_ = std::make_unique<LowState_t>();
        lowstate_->joystick = joystick_;
        lowstate_->msg_.mode_machine() = 6;            // 6 = 27-DoF G1, as in the single-robot simulator
        wireless_controller_ = std::make_unique<WirelessController_t>();
        wireless_controller_->joystick = joystick_;
        bmsstate_ = std::make_unique<BmsState_t>("rt/lf/bmsstate");
        bmsstate_->msg_.soc() = 100;
        secondary_imustate_ = std::make_unique<IMUState_t>("rt/secondary_imu");
    }

    void start()
    {
        // 1000 us period = 1 kHz, like the single-robot bridge.
        thread_ = std::make_shared<unitree::common::RecurrentThread>(
            "g1_shm_bridge", UT_CPU_ID_NONE, 1000, [this]() { this->run(); });
    }

    void run()
    {
        joystick_->update();

        // DDS LowCmd -> shared memory. Before the deploy sends anything, all gains are 0 (no torque).
        simLowCmdIPC cmd{};
        {
            std::lock_guard<std::mutex> lock(lowcmd_->mutex_);
            for (int i = 0; i < SIM_G1_NUM_MOTOR; i++) {
                auto& m = lowcmd_->msg_.motor_cmd()[i];
                cmd.q[i] = m.q();
                cmd.dq[i] = m.dq();
                cmd.kp[i] = m.kp();
                cmd.kd[i] = m.kd();
                cmd.tau[i] = m.tau();
            }
        }
        ipc_sim_multi_g1::writeLowCmd(robot_, cmd);

        // Shared memory -> DDS LowState.
        simSensorIPC s{};
        ipc_sim_multi_g1::readSensor(robot_, s);
        if (lowstate_->trylock()) {
            for (int i = 0; i < SIM_G1_NUM_MOTOR; i++) {
                lowstate_->msg_.motor_state()[i].q() = s.q[i];
                lowstate_->msg_.motor_state()[i].dq() = s.dq[i];
                lowstate_->msg_.motor_state()[i].tau_est() = s.tau_est[i];
            }
            for (int k = 0; k < 4; k++) {
                lowstate_->msg_.imu_state().quaternion()[k] = s.imu_quat[k];
            }
            double w = s.imu_quat[0], x = s.imu_quat[1], y = s.imu_quat[2], z = s.imu_quat[3];
            lowstate_->msg_.imu_state().rpy()[0] = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
            lowstate_->msg_.imu_state().rpy()[1] = std::asin(2 * (w * y - z * x));
            lowstate_->msg_.imu_state().rpy()[2] = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
            for (int k = 0; k < 3; k++) {
                lowstate_->msg_.imu_state().gyroscope()[k] = s.imu_gyro[k];
                lowstate_->msg_.imu_state().accelerometer()[k] = s.imu_acc[k];
            }
            lowstate_->msg_.tick() = std::round(s.sim_time / 1e-3);
            lowstate_->unlockAndPublish();
        }

        wireless_controller_->unlockAndPublish();
        // The single-robot bridge also publishes these two; keep them for parity.
        if (secondary_imustate_->trylock()) {
            secondary_imustate_->unlockAndPublish();
        }
        bmsstate_->unlockAndPublish();
    }

private:
    int robot_;
    std::shared_ptr<ShmJoystick> joystick_;
    std::shared_ptr<LowCmd_t> lowcmd_;
    std::unique_ptr<LowState_t> lowstate_;
    std::unique_ptr<WirelessController_t> wireless_controller_;
    std::unique_ptr<BmsState_t> bmsstate_;
    std::unique_ptr<IMUState_t> secondary_imustate_;
    unitree::common::RecurrentThreadPtr thread_;
};

static volatile std::sig_atomic_t stop_requested = 0;
static void onSigint(int) { stop_requested = 1; }  // only set a flag inside a signal handler

int main(int argc, char** argv)
{
    if (argc < 2) {
        std::cerr << "usage: g1_shm_bridge <robot 0|1> [network interface, default lo]" << std::endl;
        return 1;
    }
    const int robot = std::stoi(argv[1]);
    const std::string iface = (argc > 2) ? argv[2] : "lo";
    if (robot < 0 || robot >= SIM_MAX_G1) {
        std::cerr << "robot must be 0.." << SIM_MAX_G1 - 1 << std::endl;
        return 1;
    }

    // Wait up to 10 s for the simulator to create the shared memory.
    bool attached = false;
    for (int i = 0; i < 100 && !attached; i++) {
        attached = ipc_sim_multi_g1::initSimDataIPC(false);
        if (!attached) usleep(100000);
    }
    if (!attached) {
        std::cerr << "[bridge " << robot << "] could not attach to the simulator's shared memory." << std::endl;
        return 2;
    }

    // DDS: domain 0 and the default topics, exactly like one real robot.
    unitree::robot::ChannelFactory::Instance()->Init(0, iface);
    G1ShmBridge bridge(robot);
    bridge.start();
    std::cout << "[bridge " << robot << "] running on " << iface << std::endl;

    std::signal(SIGINT, onSigint);
    while (!stop_requested) {
        usleep(100000);
    }
    ipc_sim_multi_g1::closeSimDataIPC();
    std::cout << "[bridge " << robot << "] stopped." << std::endl;
    return 0;
}
