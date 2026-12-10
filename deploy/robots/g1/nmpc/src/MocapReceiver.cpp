#include "MocapReceiver.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <sys/time.h>
#include <time.h>

bool MocapReceiver::open(int port, const MocapLimits& limits)
{
    limits_ = limits;
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
        std::cerr << "MocapReceiver: socket failed: " << std::strerror(errno) << std::endl;
        return false;
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    if (bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "MocapReceiver: cannot listen on UDP port " << port << ": " << std::strerror(errno)
                  << " (another g1_coop_nmpc running?)" << std::endl;
        return false;
    }
    timeval tv{0, 10000};              // recv waits at most 10 ms, so the thread can notice a stop
    setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    running_ = true;
    thread_ = std::thread(&MocapReceiver::readLoop, this);
    return true;
}

MocapReceiver::~MocapReceiver()
{
    running_ = false;
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) close(fd_);
}

// Seconds on the monotonic clock: the same clock as ipc_coop_nmpc::coopNow().
static double monoNow()
{
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + 1e-9 * ts.tv_nsec;
}

void MocapReceiver::readLoop()
{
    MocapPacket pkt;
    while (running_) {
        const ssize_t n = recv(fd_, &pkt, sizeof(pkt), 0);   // waits up to 10 ms
        if (n != static_cast<ssize_t>(sizeof(pkt)) || pkt.magic != 0x4D4F4341u) continue;
        const double now = monoNow();
        std::lock_guard<std::mutex> lock(mutex_);
        handle(pkt, now);
    }
}

MocapBody MocapReceiver::body(int id) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return bodies_[id];
}

double MocapReceiver::age(int id, double now) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return bodies_[id].seen ? now - bodies_[id].tNew : 1e9;
}

void MocapReceiver::addTestFault(int id, double t0, double t1, bool freeze, const Eigen::Vector3d& offset)
{
    std::lock_guard<std::mutex> lock(mutex_);
    faults_.push_back({id, t0, t1, freeze, offset});
}

void MocapReceiver::take(MocapBody& b, const Eigen::Vector3d& p, const Eigen::Quaterniond& q, double now)
{
    b.seen = true;
    b.tNew = now;
    b.p = p;
    b.q = q;
    b.candidates = 0;
}

void MocapReceiver::handle(const MocapPacket& pkt, double now)
{
    if (pkt.id >= MOCAP_MAX_BODIES) return;
    MocapBody& b = bodies_[pkt.id];
    Eigen::Vector3d offset = Eigen::Vector3d::Zero();      // sim tests: what OptiTrack could do
    for (const TestFault& f : faults_) {
        if (f.id != static_cast<int>(pkt.id) || now < f.t0 || now >= f.t1) continue;
        if (f.freeze) return;                              // as if not seen: the bridge repeats the seq
        offset += f.offset;
    }
    if (b.seq == pkt.seq && (b.seen || b.candidates > 0)) return;   // the same pose again: not new
    b.seq = pkt.seq;
    Eigen::Quaterniond q(pkt.qw, pkt.qx, pkt.qy, pkt.qz);
    const Eigen::Vector3d p = Eigen::Vector3d(pkt.px, pkt.py, pkt.pz) + offset;
    if (!std::isfinite(p.norm()) || !std::isfinite(q.norm()) || q.norm() < 0.5) {
        b.rejected++;
        return;
    }
    q.normalize();

    if (b.seen) {
        // How far may it have moved since the last accepted pose? (gap capped: a body away
        // longer than that cannot come back somewhere new; the coordinator stops first.)
        const double gap = std::min(now - b.tNew, 0.1);
        const double dp = (p - b.p).norm();
        const double dDeg = q.angularDistance(b.q) * 180.0 / M_PI;
        if (dp <= limits_.jumpM + limits_.vmax * gap && dDeg <= limits_.jumpDeg + limits_.wmaxDeg * gap) {
            take(b, p, q, now);
        } else {
            b.rejected++;
        }
        return;
    }
    // Never accepted yet: wait for reacquire_frames poses in a row that agree with each other.
    const bool agrees = b.candidates > 0 && (p - b.pCand).norm() <= limits_.jumpM &&
                        q.angularDistance(b.qCand) * 180.0 / M_PI <= limits_.jumpDeg;
    b.candidates = agrees ? b.candidates + 1 : 1;
    b.pCand = p;
    b.qCand = q;
    if (b.candidates >= limits_.reacquireFrames) {
        std::printf("[mocap] body %u acquired\n", pkt.id);
        take(b, p, q, now);
    }
}
