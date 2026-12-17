// sim_mocap: the simulator as OptiTrack + Mocap_Est's multi_mocap_bridge. SIM ONLY.
// Reads the simulator's ground truth (shared memory) and sends, at a fixed rate, one UDP packet per
// rigid body to the coordinator, in the packet format of MultiBroadcast_node.cpp:
//   id 0 = G1_A (robot A's torso_link), 1 = G1_B (robot B's torso_link), 2 = Payload (box body),
//   3, 4, ... = Obstacle_1, _2, ... (the scene's obstacle_K posts, if a scene file is given; they do not move)
// exactly as on hardware:  ./multi_mocap_bridge <motive>:3883 127.0.0.1 15000 120 G1_A G1_B Payload
// Like the real bridge, it sends the LAST packet again (same seq) when no new pose arrived, so a
// receiver must judge freshness by seq, not by packets arriving.
//
//   ./sim_mocap [udp_port] [rate_hz] [scene.xml]      (defaults 15000, 120, no obstacles)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <regex>
#include <sstream>
#include <thread>
#include <vector>

#include "IPC_sim_structs_multi_g1.hpp"

// Same layout as MultiBroadcast_node.cpp (packed: no padding bytes between the fields).
#pragma pack(push, 1)
struct UdpPacket {
    uint32_t magic{0x4D4F4341};   // "MOCA"
    uint32_t id;                  // body number: the bridge's argument order
    uint32_t seq;                 // +1 for every NEW pose of this body
    double t;                     // [s] since the bridge started (steady clock), time of the pose
    double px, py, pz;            // world position [m]
    double qw, qx, qy, qz;        // world orientation
    double vx, vy, vz;            // finite-difference velocity [m/s] (not used by the coordinator)
    double wx, wy, wz;            // [rad/s]
};
#pragma pack(pop)

static volatile bool g_running = true;

// The scene's obstacle posts (make_coop_scene.py: <geom name="obstacle_K" type="cylinder" pos="x y z"
// size="radius half_height" ...>), in order K = 1, 2, ...: their x, y and TOP z (pos z is the post's centre).
// The coordinator takes the packet's z as the top (on hardware: marker z - obstacle_marker_above_top_m).
static std::vector<std::vector<double>> sceneObstacles(const std::string& path)
{
    std::vector<std::vector<double>> out;
    std::ifstream f(path);
    if (!f) { std::cerr << "sim_mocap: cannot read " << path << std::endl; exit(1); }
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string xml = ss.str();
    const std::regex geom("<geom name=\"obstacle_([0-9]+)\" type=\"cylinder\" pos=\"([^\"]+)\" size=\"([^\"]+)\"");
    for (std::sregex_iterator it(xml.begin(), xml.end(), geom), end; it != end; ++it) {
        const size_t k = std::stoul((*it)[1]);
        std::istringstream pos((*it)[2]), size((*it)[3]);
        std::vector<double> p(3);
        double radius = 0.0, halfHeight = 0.0;
        pos >> p[0] >> p[1] >> p[2];
        size >> radius >> halfHeight;
        p[2] += halfHeight;                          // centre -> top of the post
        if (out.size() < k) out.resize(k);
        out[k - 1] = p;
    }
    return out;
}
static void onSignal(int) { g_running = false; }

int main(int argc, char** argv)
{
    const int port = argc > 1 ? std::atoi(argv[1]) : 15000;
    const double rate = argc > 2 ? std::atof(argv[2]) : 120.0;
    const std::vector<std::vector<double>> obstacles = argc > 3 ? sceneObstacles(argv[3]) : std::vector<std::vector<double>>{};
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    if (!ipc_sim_multi_g1::initSimDataIPC(false)) {
        std::cerr << "sim_mocap: start the simulator first" << std::endl;
        return 1;
    }
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    const int nBodies = 3 + static_cast<int>(obstacles.size());
    std::vector<UdpPacket> pkt(nBodies);
    for (int i = 0; i < nBodies; i++) { pkt[i] = UdpPacket{}; pkt[i].id = static_cast<uint32_t>(i); }
    for (size_t k = 0; k < obstacles.size(); k++) {   // posts do not move: fixed pose, upright
        UdpPacket& p = pkt[3 + k];
        p.px = obstacles[k][0]; p.py = obstacles[k][1]; p.pz = obstacles[k][2];
        p.qw = 1.0;
    }
    uint64_t lastWorldSeq = 0;
    bool havePose = false;
    std::cout << "sim_mocap: G1_A, G1_B, Payload";
    for (size_t k = 0; k < obstacles.size(); k++) std::cout << ", Obstacle_" << k + 1 << " (" << obstacles[k][0] << ", " << obstacles[k][1] << ")";
    std::cout << " -> 127.0.0.1:" << port << " at " << rate << " Hz" << std::endl;

    auto next = clock::now();
    while (g_running) {
        simWorldIPC w{};
        ipc_sim_multi_g1::readWorld(w);
        if (w.seq != lastWorldSeq && w.has_box) {   // a new simulator step: new poses
            const double t = std::chrono::duration<double>(clock::now() - t0).count();
            const double* pos[3] = {w.torso_pos[0], w.torso_pos[1], w.box_pos};
            const double* quat[3] = {w.torso_quat[0], w.torso_quat[1], w.box_quat};
            for (int i = 0; i < 3; i++) {
                UdpPacket& p = pkt[i];
                const double dt = t - p.t;
                if (havePose && dt > 1e-3) {
                    p.vx = (pos[i][0] - p.px) / dt;
                    p.vy = (pos[i][1] - p.py) / dt;
                    p.vz = (pos[i][2] - p.pz) / dt;
                }
                p.seq++;
                p.t = t;
                p.px = pos[i][0]; p.py = pos[i][1]; p.pz = pos[i][2];
                p.qw = quat[i][0]; p.qx = quat[i][1]; p.qy = quat[i][2]; p.qz = quat[i][3];
            }
            for (int i = 3; i < nBodies; i++) {   // obstacles: a new pose at every simulator step, like Motive
                pkt[i].seq++;
                pkt[i].t = t;
            }
            lastWorldSeq = w.seq;
            havePose = true;
        }
        if (havePose) {
            for (int i = 0; i < nBodies; i++) sendto(fd, &pkt[i], sizeof(UdpPacket), 0, (sockaddr*)&addr, sizeof(addr));
        }
        next += std::chrono::microseconds(static_cast<int>(1e6 / rate));
        std::this_thread::sleep_until(next);
    }
    close(fd);
    return 0;
}
