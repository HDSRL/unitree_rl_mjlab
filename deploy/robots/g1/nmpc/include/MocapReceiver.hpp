// MocapReceiver: rigid-body poses from Mocap_Est's multi_mocap_bridge (UDP), for the coordinator.
// One packet per body (MultiBroadcast_node.cpp layout). The bridge re-sends the last packet when the
// body was not seen, so a pose is new only when its seq number changed: freshness is the time since
// the last NEW seq (on this PC's clock), never "a packet arrived".
#ifndef MOCAP_RECEIVER_HPP
#define MOCAP_RECEIVER_HPP

#include <Eigen/Dense>
#include <cstdint>
#include <string>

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

struct MocapBody {
    bool seen = false;            // at least one pose received
    uint32_t seq = 0;             // seq of the pose below
    double tNew = -1.0;           // when that pose arrived (coopNow() clock) [s]
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
};

class MocapReceiver
{
public:
    // Listen on 127.0.0.1:port (UDP, non-blocking). Prints and returns false if it cannot.
    bool open(int port);
    // Read every packet waiting; a body's pose is updated when its seq changed. now: coopNow().
    void poll(double now);
    const MocapBody& body(int id) const { return bodies_[id]; }
    // Seconds since the body's last NEW pose (a large number if never seen).
    double age(int id, double now) const { return bodies_[id].seen ? now - bodies_[id].tNew : 1e9; }

private:
    int fd_ = -1;
    MocapBody bodies_[MOCAP_MAX_BODIES];
};

#endif
