// sim_test_input: press gamepad buttons and switch the elastic bands off from a script, for
// running the two-G1 simulation without a person at the gamepad. SIM ONLY.
// It writes the joystick slots of both robots in the simulator's shared memory (and asks the
// gamepad thread to stop overwriting them), exactly what SharedGamepad would write.
//
//   ./sim_test_input press LT+up [hold_s] [a|b]   hold the buttons (default 0.3 s), then release;
//                                          a or b: only that robot's gamepad (default: both),
//                                          like one of two remotes on hardware
//   ./sim_test_input stick LX LY RX DUR_S    hold the sticks (-1..1) for DUR_S seconds, then centre them
//                                          (Velocity: LY = forward speed, -LX = sideways, -RX = turn)
//   ./sim_test_input bands_lower            lower both elastic bands until the feet stand (key 8)
//   ./sim_test_input bands_off              switch both elastic bands off (key 9)
//   ./sim_test_input grasp                  release the payload's stand and stick the tape (sim tests)
//   ./sim_test_input gamepad                give the joystick slots back to the real gamepad
//
// Button names: back start LB RB A B X Y up down left right LT RT
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

#include "IPC_sim_structs_multi_g1.hpp"

// Set one named button in js. Returns false for an unknown name.
static bool setButton(simJoystickIPC& js, const std::string& name)
{
    if (name == "back") js.back = 1;
    else if (name == "start") js.start = 1;
    else if (name == "LB") js.LB = 1;
    else if (name == "RB") js.RB = 1;
    else if (name == "A") js.A = 1;
    else if (name == "B") js.B = 1;
    else if (name == "X") js.X = 1;
    else if (name == "Y") js.Y = 1;
    else if (name == "up") js.up = 1;
    else if (name == "down") js.down = 1;
    else if (name == "left") js.left = 1;
    else if (name == "right") js.right = 1;
    else if (name == "LT") js.LT = 1;
    else if (name == "RT") js.RT = 1;
    else return false;
    return true;
}

static void writeBoth(const simJoystickIPC& js)
{
    for (int r = 0; r < SIM_MAX_G1; r++) ipc_sim_multi_g1::writeJoystick(r, js);
}

// robot: 0 = a, 1 = b, -1 = both.
static void writeSlots(const simJoystickIPC& js, int robot)
{
    if (robot < 0) {
        writeBoth(js);
    } else {
        ipc_sim_multi_g1::writeJoystick(robot, js);
    }
}

int main(int argc, char** argv)
{
    if (argc < 2) {
        std::cerr << "Usage: sim_test_input press LT+up [hold_s] | stick LX LY RX DUR_S | bands_lower | bands_off | grasp | gamepad" << std::endl;
        return 1;
    }
    if (!ipc_sim_multi_g1::initSimDataIPC(false)) {
        return 1;
    }
    const std::string cmd = argv[1];
    simRequestIPC req{};
    ipc_sim_multi_g1::readRequest(req);

    if (cmd == "press" && argc >= 3) {
        // "LT+up": every button but the last is a modifier, held first like a person does.
        // LT / RT are smoothed axes on the g1_ctrl side, so they need ~0.3 s to count as
        // pressed; pressed together with "up", the one-tick up.on_pressed would be missed.
        std::vector<std::string> buttons;
        std::stringstream names(argv[2]);
        std::string name;
        while (std::getline(names, name, '+')) buttons.push_back(name);
        simJoystickIPC modifiers{};
        simJoystickIPC all{};
        for (size_t i = 0; i < buttons.size(); i++) {
            if (!setButton(all, buttons[i])) {
                std::cerr << "Unknown button " << buttons[i] << std::endl;
                return 1;
            }
            if (i + 1 < buttons.size()) setButton(modifiers, buttons[i]);
        }
        const double hold = (argc >= 4) ? std::atof(argv[3]) : 0.3;
        int robot = -1;                       // both
        if (argc >= 5) {
            const std::string which = argv[4];
            if (which == "a") robot = 0;
            else if (which == "b") robot = 1;
            else {
                std::cerr << "Robot must be a or b" << std::endl;
                return 1;
            }
        }
        req.joystick_override = 1;            // the real gamepad stops writing the slots
        ipc_sim_multi_g1::writeRequest(req);
        simJoystickIPC none{};
        writeBoth(none);
        usleep(50000);
        writeSlots(modifiers, robot);
        usleep(400000);
        writeSlots(all, robot);
        usleep(static_cast<useconds_t>(hold * 1e6));
        writeBoth(none);
        std::cout << "pressed " << argv[2] << " for " << hold << " s"
                  << (robot < 0 ? "" : (robot == 0 ? " on robot a" : " on robot b")) << std::endl;
    } else if (cmd == "stick" && argc >= 6) {
        simJoystickIPC js{};
        js.lx = std::atof(argv[2]);
        js.ly = std::atof(argv[3]);
        js.rx = std::atof(argv[4]);
        const double dur = std::atof(argv[5]);
        req.joystick_override = 1;
        ipc_sim_multi_g1::writeRequest(req);
        writeBoth(js);
        usleep(static_cast<useconds_t>(dur * 1e6));
        simJoystickIPC none{};
        writeBoth(none);
        std::cout << "sticks lx " << js.lx << " ly " << js.ly << " rx " << js.rx << " for " << dur << " s" << std::endl;
    } else if (cmd == "grasp") {
        // the board onto the palms: release its stand and stick the tape (what the coordinator asks at RUN)
        req.grasp_request = 1;
        ipc_sim_multi_g1::writeRequest(req);
        std::cout << "grasp requested (stand released, tape stuck)" << std::endl;
    } else if (cmd == "bands_lower") {
        req.band_request = 1;
        ipc_sim_multi_g1::writeRequest(req);
        std::cout << "elastic bands lowering" << std::endl;
    } else if (cmd == "bands_off") {
        req.band_request = 2;
        ipc_sim_multi_g1::writeRequest(req);
        std::cout << "elastic bands off" << std::endl;
    } else if (cmd == "gamepad") {
        req.joystick_override = 0;
        req.band_request = 0;
        ipc_sim_multi_g1::writeRequest(req);
        std::cout << "joystick slots back to the gamepad" << std::endl;
    } else {
        std::cerr << "Unknown command " << cmd << std::endl;
        return 1;
    }
    ipc_sim_multi_g1::closeSimDataIPC();
    return 0;
}
