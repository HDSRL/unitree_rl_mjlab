#!/bin/bash
# HARDWARE: the OptiTrack bridge for the cooperative NMPC. Reads the Motive rigid bodies G1_A, G1_B
# and payload over VRPN and sends them at 120 Hz as UDP packets to 127.0.0.1:15000 (ids 0, 1, 2;
# config/mocap.yaml), where coop_hw_mocap_check.sh or the coordinator listen. Run it in the NORMAL
# network namespace (plain terminal: it needs the lab network). Ctrl+C to stop.
#   deploy/robots/g1/scripts/coop_hw_mocap_bridge.sh [motive_address]
# motive_address defaults to the lab's Motive PC (Mocap_Est/README.md), e.g. 128.173.27.71:3883.
# Build once: cd Mocap_Est && mkdir -p build && cd build && cmake .. && make
REPO="$(cd "$(dirname "$0")/../../../.." && pwd)"
MOTIVE="${1:-128.173.27.71:3883}"
BRIDGE="$REPO/Mocap_Est/build/multi_mocap_bridge"
if [ ! -x "$BRIDGE" ]; then
    echo "No $BRIDGE. Build it: cd $REPO/Mocap_Est && mkdir -p build && cd build && cmake .. && make"
    exit 1
fi
echo "Motive at $MOTIVE -> UDP 127.0.0.1:15000, 120 Hz: G1_A (id 0), G1_B (id 1), Payload (id 2), Obstacle_1..4 (ids 3-6)"
# Obstacle_1..4: only used by scenarios with obstacles_mocap; a body Motive does not have is simply never sent.
exec "$BRIDGE" "$MOTIVE" 127.0.0.1 15000 120 G1_A G1_B Payload Obstacle_1 Obstacle_2 Obstacle_3 Obstacle_4
