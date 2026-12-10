#!/bin/bash
# HARDWARE, NO ROBOT: what the coordinator would measure from OptiTrack. Prints once a second each
# rigid body (fresh or lost, age, rejected poses, pose), the payload frame with the offsets of
# config/mocap.yaml, and the checks (torso distance, payload height, tilts, payload x along A -> B).
# For calibrating config/mocap.yaml and finding where the capture volume ends.
# First, in another terminal (normal namespace, this PC):
#   ./multi_mocap_bridge <motive_ip>:3883 127.0.0.1 15000 120 G1_a G1_b payload
# Then:  deploy/robots/g1/scripts/coop_hw_mocap_check.sh        Ctrl+C to stop.
G1_DIR="$(cd "$(dirname "$0")/.." && pwd)"
if [ "$(id -u)" -eq 0 ]; then echo "Run without sudo."; exit 1; fi
if ! pgrep -x multi_mocap_bri > /dev/null; then
    echo "WARNING: no multi_mocap_bridge running (start it first, see the top of this script)."
fi
cd "$G1_DIR/build" && exec ./g1_mocap_check
