#include "MocapReceiver.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <iostream>

bool MocapReceiver::open(int port)
{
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
    fcntl(fd_, F_SETFL, O_NONBLOCK);   // recv returns at once when nothing is waiting
    return true;
}

void MocapReceiver::poll(double now)
{
    MocapPacket pkt;
    while (true) {
        const ssize_t n = recv(fd_, &pkt, sizeof(pkt), 0);
        if (n < 0) break;                                       // nothing more waiting
        if (n != static_cast<ssize_t>(sizeof(pkt)) || pkt.magic != 0x4D4F4341u) continue;
        if (pkt.id >= MOCAP_MAX_BODIES) continue;
        MocapBody& b = bodies_[pkt.id];
        if (b.seen && pkt.seq == b.seq) continue;               // the same pose sent again: not new
        const Eigen::Quaterniond q(pkt.qw, pkt.qx, pkt.qy, pkt.qz);
        if (q.norm() < 0.5) continue;                           // not a rotation
        b.seen = true;
        b.seq = pkt.seq;
        b.tNew = now;
        b.p = Eigen::Vector3d(pkt.px, pkt.py, pkt.pz);
        b.q = q.normalized();
    }
}
