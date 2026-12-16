#!/bin/bash
# Simulator side in ONE terminal: namespaces, the two-robot simulator, one bridge per robot.
# Then start one g1_ctrl per robot in two more terminals:  deploy/robots/g1/scripts/run_g1_ctrl.sh a  /  ... b
# Run as yourself (NOT with sudo); it asks for the sudo password once.
# Stop: close the simulator window, or Ctrl+C here. Both also stop the bridges.

if [ "$(id -u)" -eq 0 ]; then
    echo "Run without sudo: the script asks for sudo itself. (Under sudo the simulator's shared"
    echo "memory and logs would belong to root and block your next normal run.)"
    exit 1
fi

SIM_DIR="$(cd "$(dirname "$0")/.." && pwd)"   # simulate/, wherever this script is called from
BUILD_DIR="$SIM_DIR/build"
LOG_DIR="$BUILD_DIR/logs_multi"
SHM_FILE="/dev/shm/multi_g1_sim_data_ipc_v5"   # where Linux shows the shared memory as a file (name of IPC_sim_structs_multi_g1.hpp)
mkdir -p "$LOG_DIR"
# The real OptiTrack bridge sends to the same UDP port as sim_mocap: the coordinator would get both.
# (Linux keeps 15 characters of a program name: multi_mocap_bridge -> multi_mocap_bri)
if pgrep -x multi_mocap_bri > /dev/null; then
    echo "The real mocap bridge (multi_mocap_bridge) is running: stop it first (Ctrl+C in its terminal)."
    exit 1
fi

sudo -v || exit 1                               # ask for the sudo password now, once
sudo "$SIM_DIR/scripts/two_g1_netns.sh" up > /dev/null

# trap: run cleanup() whenever this script exits (window closed, Ctrl+C, error).
# Programs started with & in a script ignore Ctrl+C, so they must be stopped here.
cleanup() {
    echo "Stopping bridges and simulator..."
    pkill -INT -u "$USER" -x g1_shm_bridge      # -x: exact program name, so it cannot match this script
    pkill -INT -u "$USER" -x sim_mocap
    kill "$SIM_PID" 2>/dev/null
}
trap cleanup EXIT

# 1. Simulator. Remove a stale block first, then wait until the simulator has created the new one:
#    a bridge that attached to the old block would read nothing, with no error.
# The scene (-s ...), for sim_mocap's obstacle posts: absolute, or relative to the repository.
SCENE_FILE=""; prev=""
for a in "$@"; do [ "$prev" = "-s" ] && SCENE_FILE="$a"; prev="$a"; done
if [ -n "$SCENE_FILE" ] && [ "${SCENE_FILE#/}" = "$SCENE_FILE" ]; then SCENE_FILE="$SIM_DIR/../$SCENE_FILE"; fi
rm -f "$SHM_FILE"
cd "$BUILD_DIR"
./unitree_mujoco_multi "$@" &                   # & = run in the background; "$@" = this script's arguments,
                                                # e.g. -s src/assets/robots/unitree_g1/xmls/scene_two_g1_coop.xml
SIM_PID=$!                                      # $! = process id of the last background program
until [ -e "$SHM_FILE" ]; do sleep 0.1; done
# The simulator as motion capture for g1_coop_nmpc (Mocap_Est UDP packets: G1_A, G1_B, Payload, Obstacle_1..).
./sim_mocap 15000 120 ${SCENE_FILE:+"$SCENE_FILE"} > "$LOG_DIR/sim_mocap.log" 2>&1 &   # + the scene's obstacle posts

# 2. One bridge per robot, each in its own network namespace, output to a log file.
#    One foreground sudo starts both and returns at once. setsid gives each bridge its own
#    session with NO terminal: a sudo left running on this terminal switches it to raw mode,
#    and then Ctrl+C never reaches this script.
#    "..." (double quotes): $USER and $LOG_DIR are filled in HERE, as you, before sudo runs.
sudo bash -c "
  setsid ip netns exec g1a sudo -u $USER ./g1_shm_bridge 0 lo < /dev/null > $LOG_DIR/bridge_a.log 2>&1 &
  setsid ip netns exec g1b sudo -u $USER ./g1_shm_bridge 1 lo < /dev/null > $LOG_DIR/bridge_b.log 2>&1 &
"
echo "Simulator and bridges running (bridge logs: $LOG_DIR)."
echo "Now, in two more terminals:  deploy/robots/g1/scripts/run_g1_ctrl.sh a   and   deploy/robots/g1/scripts/run_g1_ctrl.sh b"
wait "$SIM_PID"                                 # block here until the simulator window is closed