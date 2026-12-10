// MocapReceiver: rigid-body poses from Mocap_Est's multi_mocap_bridge (UDP), for the coordinator,
// with the first safety checks on each body.
//
// Freshness: the bridge re-sends the last packet when the body was not seen, so a pose is new only
// when its seq number changed; a body is fresh while its last ACCEPTED pose is younger than stale_s.
// Jumps: a new pose farther from the last accepted one than the body can move (jump_m + vmax * gap,
// jump_deg + wmax * gap, gap capped at 0.1 s) is rejected: OptiTrack swaps or loses markers near the
// edge of its volume. A body is never re-placed somewhere it cannot have walked to: if it stays
// away, it stays rejected, goes stale, and the coordinator stops.
// First acquisition: reacquire_frames poses in a row that agree with each other.
#ifndef MOCAP_RECEIVER_HPP
#define MOCAP_RECEIVER_HPP

#include <Eigen/Dense>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#define MOCAP_MAX_BODIES 8

// The packet of MultiBroadcast_node.cpp (packed: no padding bytes).
#pragma pack(push, 1)
struct MocapPacket {
    uint32_t magic;               // 0x4D4F4341 "MOCA"
    uint32_t id;                  // body number (the bridge's argument order)
    uint32_t seq;                 // +1 for every new pose of this body
    double t;                     // bridge time of the pose [s] (another clock: not used)
    double px, py, pz;            // world position [m]
    double qw, qx, qy, qz;        // world orientation
    double vx, vy, vz, wx, wy, wz;
};
#pragma pack(pop)

struct MocapLimits {
    double staleS = 0.05;         // a body is lost when its last accepted pose is older [s]
    double jumpM = 0.03;          // a new pose may differ from the last accepted one by this ...
    double jumpDeg = 5.0;
    double vmax = 1.0;            // ... plus what the body can move since then [m/s], [deg/s]
    double wmaxDeg = 120.0;
    int reacquireFrames = 12;     // agreeing poses before a body is first accepted (0.1 s at 120 Hz)
};

struct MocapBody {
    bool seen = false;            // a pose was accepted at least once
    uint32_t seq = 0;             // seq of the last packet looked at
    double tNew = -1.0;           // when the accepted pose arrived (coopNow() clock) [s]
    Eigen::Vector3d p = Eigen::Vector3d::Zero();     // last accepted pose
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    int rejected = 0;             // rejected poses since the start
    int candidates = 0;           // rejected poses in a row that agree with each other
    Eigen::Vector3d pCand = Eigen::Vector3d::Zero();
    Eigen::Quaterniond qCand = Eigen::Quaterniond::Identity();
};

// Packets are read by a thread of its own as they arrive (~1 kHz), so every pose gets the time it
// arrived; the coordinator, at 10 Hz, takes copies of the bodies.
class MocapReceiver
{
public:
    ~MocapReceiver();
    // Listen on 127.0.0.1:port (UDP) and start the reading thread. Prints and returns false if it cannot.
    bool open(int port, const MocapLimits& limits);
    // A copy of a body's state (taken under the lock: the thread may be writing it).
    MocapBody body(int id) const;
    // Seconds since the body's last ACCEPTED pose (a large number if never). now: coopNow().
    double age(int id, double now) const;
    bool fresh(int id, double now) const { return age(id, now) < limits_.staleS; }

    // Sim tests only: what the network would do to a body between t0 and t1 (coopNow() clock).
    // freeze: its packets repeat the last seq (lost by OptiTrack); offset: added to its positions
    // (a marker swap or out-of-range jump).
    void addTestFault(int id, double t0, double t1, bool freeze, const Eigen::Vector3d& offset);

private:
    void readLoop();                                 // the thread
    void handle(const MocapPacket& pkt, double now); // one packet (under the lock)
    void take(MocapBody& b, const Eigen::Vector3d& p, const Eigen::Quaterniond& q, double now);

    mutable std::mutex mutex_;
    std::thread thread_;
    std::atomic<bool> running_{false};

    int fd_ = -1;
    MocapLimits limits_;
    MocapBody bodies_[MOCAP_MAX_BODIES];
    struct TestFault { int id; double t0, t1; bool freeze; Eigen::Vector3d offset; };
    std::vector<TestFault> faults_;
};

#endif
