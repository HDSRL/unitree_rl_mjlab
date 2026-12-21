// sim_mocap: the simulator as OptiTrack + Mocap_Est's multi_mocap_bridge. SIM ONLY.
// Reads the simulator's ground truth (shared memory) and sends, at a fixed rate, one UDP packet per
// rigid body to the coordinator, in the packet format of MultiBroadcast_node.cpp:
//   id 0 = G1_A (robot A's torso_link), 1 = G1_B (robot B's torso_link), 2 = Payload (box body),
//   3, 4, ... = Obstacle_1, _2, ... (the scene's obstacle_K posts, if a scene file is given; they do not move)
//   and the scene's bar_K (horizontal cylinders, make_coop_scene.py) as Obstacle_K: like the real bar's Motive
//   body, made with the cylinder upright, the pose is its MARKER END (the end its axis points to) with the
//   body's z axis along the bar (the coordinator: centre = end - axis * length / 2 in sim)
// exactly as on hardware:  ./multi_mocap_bridge <motive>:3883 127.0.0.1 15000 120 G1_A G1_B Payload
// Like the real bridge, it sends the LAST packet again (same seq) when no new pose arrived, so a
// receiver must judge freshness by seq, not by packets arriving.
//
//   ./sim_mocap [udp_port] [rate_hz] [scene.xml]      (defaults 15000, 120, no obstacles)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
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
// The scene's bars (make_coop_scene.py: <geom name="bar_K" type="cylinder" pos="x y z" size="radius half_length"
// zaxis="ax ay az" ...>): K -> {end x, y, z, quaternion w, x, y, z}: the end the axis points to, and the
// rotation taking z to the axis.
static std::vector<std::pair<int, std::vector<double>>> sceneBars(const std::string& path)
{
    std::vector<std::pair<int, std::vector<double>>> out;
    std::ifstream f(path);
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string xml = ss.str();
    const std::regex geom("<geom name=\"bar_([0-9]+)\" type=\"cylinder\" pos=\"([^\"]+)\" size=\"([^\"]+)\" zaxis=\"([^\"]+)\"");
    for (std::sregex_iterator it(xml.begin(), xml.end(), geom), end; it != end; ++it) {
        std::istringstream pos((*it)[2]), size((*it)[3]), ax((*it)[4]);
        double c[3], a[3], r = 0.0, hl = 0.0;
        pos >> c[0] >> c[1] >> c[2];
        size >> r >> hl;
        ax >> a[0] >> a[1] >> a[2];
        const double n = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        for (double& v : a) v /= n;
        // Quaternion taking z = (0, 0, 1) to a: axis z x a, angle acos(a_z) (half-angle form).
        double qw = std::sqrt(0.5 * (1.0 + a[2])), qx = 0.0, qy = 0.0, qz = 0.0;
        if (qw > 1e-6) { qx = -a[1] / (2 * qw); qy = a[0] / (2 * qw); }
        else { qw = 0.0; qx = 1.0; }                 // a = -z: half a turn about x
        out.push_back({std::stoi((*it)[1]), {c[0] + hl * a[0], c[1] + hl * a[1], c[2] + hl * a[2], qw, qx, qy, qz}});
    }
    return out;
}
// Sim tests of a moving bar: <!-- sim_motion bar_K: AXIS AMPLITUDE PERIOD --> (make_coop_scene.py) -> K ->
// {axis 0 z / 1 side / 2 along, amplitude [m], period [s]}: the bar's mocap pose moves by amplitude sin(2 pi t /
// period) along world z, horizontally across the bar, or along the bar (t from sim_mocap's first pose).
struct BarMotion { int axis; double amplitude, period; };
static std::vector<std::pair<int, BarMotion>> sceneBarMotions(const std::string& path)
{
    std::vector<std::pair<int, BarMotion>> out;
    std::ifstream f(path);
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string xml = ss.str();
    const std::regex com("<!-- sim_motion bar_([0-9]+): (z|side|along) ([-0-9.eE]+) ([-0-9.eE]+) -->");
    for (std::sregex_iterator it(xml.begin(), xml.end(), com), end; it != end; ++it) {
        const std::string a = (*it)[2];
        out.push_back({std::stoi((*it)[1]), {a == "z" ? 0 : (a == "side" ? 1 : 2), std::stod((*it)[3]), std::stod((*it)[4])}});
    }
    return out;
}
// Sim tests of a moving post (a person walking up and away): <!-- sim_motion post_K: X1 Y1 PERIOD DELAY -->
// (make_coop_scene.py, scenario key obstacles_motion) -> K -> the post's mocap position moves from its scene position
// toward (X1, Y1) [m, world] and back: p0 + (p1 - p0) (1 - cos(2 pi (t - DELAY) / PERIOD)) / 2 for t > DELAY,
// repeating; t from sim_mocap's first pose (the NMPC run starts ~35-40 s later). Its top height stays.
struct PostMotion { double x1, y1, period, delay; };
static std::vector<std::pair<int, PostMotion>> scenePostMotions(const std::string& path)
{
    std::vector<std::pair<int, PostMotion>> out;
    std::ifstream f(path);
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string xml = ss.str();
    const std::regex com("<!-- sim_motion post_([0-9]+): ([-0-9.eE]+) ([-0-9.eE]+) ([-0-9.eE]+) ([-0-9.eE]+) -->");
    for (std::sregex_iterator it(xml.begin(), xml.end(), com), end; it != end; ++it)
        out.push_back({std::stoi((*it)[1]), {std::stod((*it)[2]), std::stod((*it)[3]), std::stod((*it)[4]), std::stod((*it)[5])}});
    return out;
}
static void onSignal(int) { g_running = false; }

int main(int argc, char** argv)
{
    const int port = argc > 1 ? std::atoi(argv[1]) : 15000;
    const double rate = argc > 2 ? std::atof(argv[2]) : 120.0;
    const std::vector<std::vector<double>> obstacles = argc > 3 ? sceneObstacles(argv[3]) : std::vector<std::vector<double>>{};
    const std::vector<std::pair<int, std::vector<double>>> bars = argc > 3 ? sceneBars(argv[3]) : std::vector<std::pair<int, std::vector<double>>>{};
    const std::vector<std::pair<int, BarMotion>> motions = argc > 3 ? sceneBarMotions(argv[3]) : std::vector<std::pair<int, BarMotion>>{};
    const std::vector<std::pair<int, PostMotion>> postMotions = argc > 3 ? scenePostMotions(argv[3]) : std::vector<std::pair<int, PostMotion>>{};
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
    int nBodies = 3 + static_cast<int>(obstacles.size());
    for (const auto& b : bars) nBodies = std::max(nBodies, 3 + b.first);
    if (nBodies > 8) { std::cerr << "sim_mocap: at most Obstacle_5 (8 bodies)" << std::endl; return 1; }
    std::vector<UdpPacket> pkt(nBodies);
    std::vector<bool> used(nBodies, false);
    for (int i = 0; i < nBodies; i++) { pkt[i] = UdpPacket{}; pkt[i].id = static_cast<uint32_t>(i); }
    for (int i = 0; i < 3; i++) used[i] = true;
    for (size_t k = 0; k < obstacles.size(); k++) {   // posts do not move: fixed pose, upright
        if (obstacles[k].size() < 3) continue;        // no obstacle_K for this K in the scene (numbering gap)
        UdpPacket& p = pkt[3 + k];
        p.px = obstacles[k][0]; p.py = obstacles[k][1]; p.pz = obstacles[k][2];
        p.qw = 1.0;
        used[3 + k] = true;
    }
    for (const auto& b : bars) {                      // bars: fixed pose, their marker end
        const int i = 2 + b.first;                    // bar_K = Obstacle_K = body 3 + K - 1
        if (used[i]) { std::cerr << "sim_mocap: bar_" << b.first << " and a post are both Obstacle_" << b.first << std::endl; return 1; }
        UdpPacket& p = pkt[i];
        p.px = b.second[0]; p.py = b.second[1]; p.pz = b.second[2];
        p.qw = b.second[3]; p.qx = b.second[4]; p.qy = b.second[5]; p.qz = b.second[6];
        used[i] = true;
    }
    uint64_t lastWorldSeq = 0;
    bool havePose = false;
    std::cout << "sim_mocap: G1_A, G1_B, Payload";
    for (size_t k = 0; k < obstacles.size(); k++)
        if (obstacles[k].size() >= 3) std::cout << ", Obstacle_" << k + 1 << " (" << obstacles[k][0] << ", " << obstacles[k][1] << ")";
    for (const auto& b : bars) std::cout << ", Obstacle_" << b.first << " = bar, marker end (" << b.second[0] << ", " << b.second[1] << ", " << b.second[2] << ")";
    for (const auto& m : motions)
        std::cout << ", bar_" << m.first << " MOVING (" << (m.second.axis == 0 ? "z" : m.second.axis == 1 ? "side" : "along")
                  << " +-" << m.second.amplitude << " m, period " << m.second.period << " s)";
    for (const auto& m : postMotions) {
        if (m.first < 1 || m.first > static_cast<int>(obstacles.size()) || obstacles[m.first - 1].size() < 3) {
            std::cerr << "sim_mocap: sim_motion post_" << m.first << " but no obstacle_" << m.first << " post in the scene" << std::endl;
            return 1;
        }
        std::cout << ", Obstacle_" << m.first << " MOVING to (" << m.second.x1 << ", " << m.second.y1 << ") and back, period "
                  << m.second.period << " s, from t = " << m.second.delay << " s";
    }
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
            for (const auto& m : motions) {       // moving bars: rest pose + amplitude sin(2 pi t / period) along the axis
                for (const auto& b : bars) {
                    if (b.first != m.first) continue;
                    const double* q = &b.second[3];   // body z = bar axis: a = R(q) z
                    const double ax = 2 * (q[1] * q[3] + q[0] * q[2]), ay = 2 * (q[2] * q[3] - q[0] * q[1]);
                    double dir[3] = {0.0, 0.0, 1.0};
                    if (m.second.axis == 1) { const double n = std::hypot(ax, ay); dir[0] = -ay / n; dir[1] = ax / n; dir[2] = 0.0; }
                    if (m.second.axis == 2) { dir[0] = ax; dir[1] = ay; dir[2] = 1.0 - 2 * (q[1] * q[1] + q[2] * q[2]); }
                    const double off = m.second.amplitude * std::sin(2 * M_PI * t / m.second.period);
                    UdpPacket& p = pkt[2 + b.first];
                    p.px = b.second[0] + off * dir[0]; p.py = b.second[1] + off * dir[1]; p.pz = b.second[2] + off * dir[2];
                }
            }
            for (const auto& m : postMotions) {   // moving posts: scene position -> (x1, y1) -> back, smooth
                const std::vector<double>& o = obstacles[m.first - 1];
                const double tau = t - m.second.delay;
                const double sm = tau > 0.0 ? 0.5 * (1.0 - std::cos(2 * M_PI * tau / m.second.period)) : 0.0;
                UdpPacket& p = pkt[2 + m.first];
                p.px = o[0] + sm * (m.second.x1 - o[0]);
                p.py = o[1] + sm * (m.second.y1 - o[1]);
            }
            for (int i = 3; i < nBodies; i++) {   // obstacles: a new pose at every simulator step, like Motive
                if (!used[i]) continue;           // no such body in the scene: never sent a new pose
                pkt[i].seq++;
                pkt[i].t = t;
            }
            lastWorldSeq = w.seq;
            havePose = true;
        }
        if (havePose) {
            for (int i = 0; i < nBodies; i++)
                if (used[i]) sendto(fd, &pkt[i], sizeof(UdpPacket), 0, (sockaddr*)&addr, sizeof(addr));
        }
        next += std::chrono::microseconds(static_cast<int>(1e6 / rate));
        std::this_thread::sleep_until(next);
    }
    close(fd);
    return 0;
}
