// g1_mocap_check: look at the motion capture the coordinator will use, with no robot involved.
// Reads Mocap_Est's bridge with the coordinator's receiver and config (config/mocap.yaml: port,
// bodies, hardware offsets, safety limits) and prints once a second, per rigid body: fresh or lost,
// age of the last accepted pose, rejected poses, position and yaw / pitch / roll; for the payload
// also the NMPC payload frame (offset applied); then the checks that need no robot.
// Use it to calibrate config/mocap.yaml and to find where the capture volume ends.
//
//   ./g1_mocap_check        hardware: the offsets of config/mocap.yaml
//   ./g1_mocap_check sim    simulator (sim_mocap sends the frames themselves: no offsets)
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <string>
#include <thread>

#include <Eigen/Dense>

#include "IPC_coop_nmpc.hpp"   // coopNow(): the receiver's clock
#include "MocapConfig.hpp"
#include "MocapReceiver.hpp"

static volatile bool g_stop = false;
static void onSigint(int) { g_stop = true; }

// Yaw, pitch, roll (Z-Y-X) of a rotation [deg].
static Eigen::Vector3d yprDeg(const Eigen::Matrix3d& R)
{
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    const double pitch = -std::asin(std::max(-1.0, std::min(1.0, R(2, 0))));
    const double roll = std::atan2(R(2, 1), R(2, 2));
    return Eigen::Vector3d(yaw, pitch, roll) * 180.0 / M_PI;
}

static double tiltDeg(const Eigen::Matrix3d& R)
{
    return std::acos(std::max(-1.0, std::min(1.0, R(2, 2)))) * 180.0 / M_PI;
}

int main(int argc, char** argv)
{
    const bool sim = argc > 1 && std::string(argv[1]) == "sim";
    const MocapConfig cfg = loadMocapConfig(MOCAP_CONFIG, !sim);
    MocapReceiver mocap;
    if (!mocap.open(cfg.port, cfg.limits)) return 1;
    std::signal(SIGINT, onSigint);
    const Eigen::Vector3d ta = cfg.torsoOffset[0].translation(), tb = cfg.torsoOffset[1].translation();
    const Eigen::Vector3d pp = cfg.payloadOffset.translation();
    std::printf("Mocap check (%s), UDP port %d, bodies G1_A = %d, G1_B = %d, Payload = %d (%s)\n",
                sim ? "simulator, no offsets" : "hardware offsets", cfg.port, cfg.id[0], cfg.id[1], cfg.id[2], MOCAP_CONFIG);
    std::printf("  torso_offset_a (%.3f %.3f %.3f) m, torso_offset_b (%.3f %.3f %.3f) m, payload_offset (%.3f %.3f %.3f) m. "
                "Ctrl+C to stop.\n", ta.x(), ta.y(), ta.z(), tb.x(), tb.y(), tb.z(), pp.x(), pp.y(), pp.z());

    const char* names[3] = {"G1_A", "G1_B", "Payload"};
    while (!g_stop) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        const double now = ipc_coop_nmpc::coopNow();
        std::printf("\n");
        bool allFresh = true;
        Eigen::Isometry3d T[3];
        for (int i = 0; i < 3; i++) {
            const MocapBody b = mocap.body(cfg.id[i]);
            const bool fresh = mocap.fresh(cfg.id[i], now);
            allFresh = allFresh && fresh;
            if (!b.seen) {
                std::printf("%-8s NOT SEEN (no packets with id %d, or not 12 agreeing poses yet)\n", names[i], cfg.id[i]);
                continue;
            }
            T[i] = bodyPose(b);
            const Eigen::Vector3d ypr = yprDeg(T[i].linear());
            std::printf("%-8s %-5s age %5.0f ms  rejected %4d | rigid body (%7.3f %7.3f %6.3f) m  yaw %6.1f pitch %5.1f roll %5.1f deg\n",
                        names[i], fresh ? "ok" : "LOST", 1000 * mocap.age(cfg.id[i], now), b.rejected, b.p.x(), b.p.y(), b.p.z(),
                        ypr.x(), ypr.y(), ypr.z());
        }
        if (!allFresh) {
            std::printf("checks: not all three bodies fresh\n");
            continue;
        }
        const Eigen::Isometry3d torsoA = T[0] * cfg.torsoOffset[0], torsoB = T[1] * cfg.torsoOffset[1];
        const Eigen::Isometry3d payload = T[2] * cfg.payloadOffset;
        const Eigen::Vector3d pyr = yprDeg(payload.linear());
        std::printf("payload frame (palm plane, offset applied): (%.3f %.3f %.3f) m, yaw %.1f deg\n", payload.translation().x(),
                    payload.translation().y(), payload.translation().z(), pyr.x());
        // Checks that need no robot (the coordinator also checks the pelvis heights with the robots' FK).
        const double d = std::hypot(torsoA.translation().x() - torsoB.translation().x(),
                                    torsoA.translation().y() - torsoB.translation().y());
        const Eigen::Vector3d mid = 0.5 * (torsoA.translation() + torsoB.translation());
        const double off = std::hypot(payload.translation().x() - mid.x(), payload.translation().y() - mid.y());
        // The payload's x should point from robot A to robot B.
        const Eigen::Vector3d ab = torsoB.translation() - torsoA.translation();
        const double xAlign = std::atan2(ab.y(), ab.x()) * 180.0 / M_PI - pyr.x();
        const double xAlignW = std::remainder(xAlign, 360.0);
        const bool distOk = d >= cfg.robotDist[0] && d <= cfg.robotDist[1];
        const bool zOk = payload.translation().z() >= cfg.payloadZ[0] && payload.translation().z() <= cfg.payloadZ[1];
        const double tilts[3] = {tiltDeg(torsoA.linear()), tiltDeg(torsoB.linear()), tiltDeg(payload.linear())};
        const bool tiltOk = tilts[0] <= cfg.maxTiltDeg && tilts[1] <= cfg.maxTiltDeg && tilts[2] <= cfg.maxTiltDeg;
        std::printf("checks: torsos %.2f m apart (%.2f-%.2f) %s | payload height %.3f m (%.2f-%.2f) %s | tilts %.0f %.0f %.0f deg %s\n",
                    d, cfg.robotDist[0], cfg.robotDist[1], distOk ? "ok" : "OUT", payload.translation().z(), cfg.payloadZ[0],
                    cfg.payloadZ[1], zOk ? "ok" : "OUT", tilts[0], tilts[1], tilts[2], tiltOk ? "ok" : "OUT");
        std::printf("        payload %.2f m from the middle of the torsos; its x is %.0f deg from the A -> B direction %s\n", off,
                    xAlignW, std::fabs(xAlignW) < 15 ? "(ok)" : "(should be ~0: payload x must point from A to B)");
    }
    return 0;
}
