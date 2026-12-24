// One stop for all robots of a multi-robot run (g1_ctrl --robot a|b). Called by CtrlFSM every
// FSM tick (1 kHz). Single-robot runs (no --robot) do not create it, so they are unchanged.
//
// Rules (shared state in IPC_shared_structs_multi_g1.hpp):
//   1. Any robot that goes to Passive from an active state sets stop_all: LT + B on its remote,
//      a safety trip, or lost LowState. Its partner sees stop_all and goes to Passive too.
//      LT + B on a robot that is already in Passive also sets it (Passive: LT + B in config.yaml).
//   2. A robot in an active state whose partner g1_ctrl has not ticked for kPartnerTimeoutNs
//      (crashed, killed, frozen) sets stop_all and goes to Passive.
//   3. Ctrl+C (SIGINT) or SIGTERM on a g1_ctrl sets stop_all before the process ends, so the
//      partner stops at once instead of after the timeout.
//   4. Leaving Passive (LT + up) is refused while the partner g1_ctrl is not running, or while
//      stop_all is set and the partner has not reached Passive yet. Leaving Passive clears stop_all.
// Passive = damping only: a free-standing robot falls. Multi-robot hardware tests: gantries.
#pragma once

#include <csignal>
#include <memory>
#include <string>

#include <spdlog/spdlog.h>

#include "IPC_shared_structs_multi_g1.hpp"

class MultiRobotStop
{
public:
    // A partner that has not ticked for this long counts as not running (same as the 200 ms
    // LowState timeout in main.cpp). The FSM ticks every 1 ms, so 200 ticks were missed.
    static constexpr int64_t kPartnerTimeoutNs = 200 * 1000000LL;

    // robot_name: "a" or "b" (g1_ctrl --robot). passive_id: FSM id of Passive in config.yaml.
    MultiRobotStop(const std::string& robot_name, int passive_id) : passive_id_(passive_id)
    {
        // a, b (, c in a 3-robot build): robot index 0, 1 (, 2)
        if (robot_name.size() == 1 && robot_name[0] >= 'a' && robot_name[0] < 'a' + MULTI_G1_MAX_ROBOTS) {
            me_ = robot_name[0] - 'a';
        } else {
            spdlog::critical("[multi] --robot must be a .. {} (got '{}')", char('a' + MULTI_G1_MAX_ROBOTS - 1), robot_name);
            return;
        }
        partner_ = (me_ + 1) % MULTI_G1_MAX_ROBOTS;   // two robots: the other one; more: see partnersRunning()
        block_ = ipc_shared_multi_g1::attachShared();
        if (block_) {
            spdlog::info("[multi] shared stop on: robot {} (L2 + B on either remote stops both robots)", name(me_));
        }
    }

    bool ok() const { return block_ != nullptr; }

    // Every FSM tick. current: the current state id; next: the transition the state's own checks
    // asked for (0 = none). Returns the transition to make (0 = none).
    int check(int current, int next)
    {
        const int64_t now = ipc_shared_multi_g1::nowNs();
        block_->robot[me_].heartbeat_ns.store(now);
        block_->robot[me_].state.store(current);

        // every other robot must be running (two robots: the partner; three: both others)
        bool partner_running = true;
        for (int r = 0; r < MULTI_G1_MAX_ROBOTS; r++) {
            if (r == me_) continue;
            const int64_t beat = block_->robot[r].heartbeat_ns.load();
            if (!(beat > 0 && now - beat < kPartnerTimeoutNs)) { partner_running = false; partner_ = r; }
        }
        const bool active = current != passive_id_;

        if (active) {
            // Rule 1, the partner's side: someone stopped, so this robot stops too.
            if (block_->stop_all.load()) {
                spdlog::warn("[multi] shared stop from robot {} ({}): going to Passive",
                             name(block_->stop_source.load()), reason(block_->stop_reason.load()));
                return passive_id_;
            }
            // Rule 2: the partner's g1_ctrl stopped ticking.
            if (!partner_running) {
                requestStop(MULTI_G1_STOP_PARTNER_LOST);
                spdlog::warn("[multi] robot {}'s g1_ctrl is not running: both robots to Passive", name(partner_));
                return passive_id_;
            }
            // Rule 1, this robot's side: it goes to Passive on its own, so everyone stops.
            if (next == passive_id_) {
                requestStop(MULTI_G1_STOP_PASSIVE);
                spdlog::warn("[multi] robot {} goes to Passive: shared stop for both robots", name(me_));
            }
            return next;
        }

        // In Passive and asked for Passive: L2 + B on this robot's remote (config.yaml, Passive
        // transitions), or its LowState is lost. This robot is already stopped; stop the other one.
        if (next == passive_id_) {
            if (block_->stop_all.load() == 0) {
                requestStop(MULTI_G1_STOP_PASSIVE);
                spdlog::warn("[multi] L2 + B on robot {} (already in Passive): shared stop for both robots", name(me_));
            }
            return 0;
        }

        // In Passive. Rule 4: leave it only when it is safe for both robots.
        if (next != 0 && next != passive_id_) {
            if (!partner_running) {
                warnRateLimited(now, "[multi] robot " + std::string(name(partner_)) +
                                         "'s g1_ctrl is not running: staying in Passive");
                return 0;
            }
            bool others_passive = true;
            for (int r = 0; r < MULTI_G1_MAX_ROBOTS; r++)
                if (r != me_ && block_->robot[r].state.load() != passive_id_) { others_passive = false; partner_ = r; }
            if (block_->stop_all.load() && !others_passive) {
                warnRateLimited(now, "[multi] shared stop: waiting for robot " + std::string(name(partner_)) +
                                         " to reach Passive");
                return 0;
            }
            if (block_->stop_all.exchange(0)) {
                spdlog::info("[multi] shared stop cleared by robot {} (leaving Passive)", name(me_));
            }
        }
        return next;
    }

    // Rule 3. Called from a signal handler: only lock-free atomic stores, which are safe there.
    void stopFromSignal()
    {
        if (!block_) return;
        requestStop(MULTI_G1_STOP_CTRL_C);
        block_->robot[me_].heartbeat_ns.store(0);   // "not running" from now on
    }

private:
    int me_ = -1;
    int partner_ = -1;
    int passive_id_ = 1;
    multiG1SharedIPCBlock* block_ = nullptr;
    int64_t last_warn_ns_ = 0;

    // Set stop_all; keep the first source and reason if it is already set.
    void requestStop(int why)
    {
        int32_t expected = 0;
        // Write the details before the flag, so whoever sees the flag also sees them.
        if (block_->stop_all.load() == 0) {
            block_->stop_source.store(me_);
            block_->stop_reason.store(why);
        }
        block_->stop_all.compare_exchange_strong(expected, 1);
    }

    void warnRateLimited(int64_t now, const std::string& msg)
    {
        if (now - last_warn_ns_ > 1000000000LL) {   // at most once per second
            spdlog::warn("{}", msg);
            last_warn_ns_ = now;
        }
    }

    static const char* name(int robot) { return robot == 0 ? "a" : (robot == 1 ? "b" : (robot == 2 ? "c" : "?")); }

    static const char* reason(int why)
    {
        switch (why) {
            case MULTI_G1_STOP_PASSIVE: return "went to Passive: L2 + B, safety trip or lost LowState";
            case MULTI_G1_STOP_PARTNER_LOST: return "its partner g1_ctrl stopped";
            case MULTI_G1_STOP_CTRL_C: return "g1_ctrl stopped with Ctrl+C";
            default: return "?";
        }
    }
};

// The one MultiRobotStop of this process, for the signal handler (set by CtrlFSM::start()).
inline MultiRobotStop* g_multi_robot_stop = nullptr;

// SIGINT / SIGTERM: tell the partner first, then end the process exactly as before.
inline void multiRobotStopSignalHandler(int sig)
{
    if (g_multi_robot_stop) g_multi_robot_stop->stopFromSignal();
    std::signal(sig, SIG_DFL);   // back to the default action (terminate) ...
    std::raise(sig);             // ... and take it
}
