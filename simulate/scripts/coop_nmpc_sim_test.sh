#!/bin/bash
# Unattended end-to-end run of the two-G1 cooperative NMPC in simulation:
#   simulator (scene of the scenario) + one bridge and one g1_ctrl per robot + coordinator,
#   buttons pressed by sim_test_input (no gamepad needed), and per-robot network namespaces
#   made with "unshare -rn" (no sudo needed: a user namespace makes you root inside it only).
# Usage:  coop_nmpc_sim_test.sh [--scenario NAME] [--headless] [--out DIR] [-- COORDINATOR OPTIONS]
#   --scenario  deploy/robots/g1/nmpc/scenarios/NAME.yaml (default advisor); its scene
#               scene_two_g1_coop_NAME.xml must exist (simulate/scripts/make_coop_scene.py)
#   --headless  run the viewer on a virtual screen (Xvfb), e.g. over ssh
#   --out       where the terminal output of every program goes (default /tmp/coop_nmpc_<time>)
#   --          everything after it goes to g1_coop_nmpc, e.g. measurement noise:
#               -- --estimate palms --noise-palm 1 --noise-palm-bias 1 --tag noise1
#               (./g1_coop_nmpc --help lists them)
# The NMPC log (CSV) goes to deploy/robots/g1/log/coop_nmpc/, the g1_ctrl CSVs to
# deploy/robots/g1/log/deployment/ (coop_*). Plot: nmpc/matlab/plot_coop_nmpc_log.m
#
# By hand with the gamepad instead: see doc/coop_nmpc.md.

REPO="$(cd "$(dirname "$0")/../.." && pwd)"
SIM_BUILD="$REPO/simulate/build"
DEPLOY_BUILD="$REPO/deploy/robots/g1/build"
SCENARIO=advisor
HEADLESS=""
OUT="/tmp/coop_nmpc_$(date +%Y-%m-%d_%H-%M-%S)"
COORD_ARGS=()                                   # extra options for g1_coop_nmpc (after --)
REAL_MOCAP=""                                   # --real-mocap: no sim_mocap; the real bridge or a replay sends
while [ $# -gt 0 ]; do                          # read the options one by one
    case "$1" in
        --scenario) SCENARIO="$2"; shift 2 ;;
        --headless) HEADLESS=yes; shift ;;
        --out)      OUT="$2"; shift 2 ;;
        --real-mocap) REAL_MOCAP=yes; shift ;;
        --)         shift; COORD_ARGS=("$@"); break ;;   # the rest is for the coordinator
        *) echo "Usage: $0 [--scenario NAME] [--headless] [--out DIR] [-- COORDINATOR OPTIONS]"; exit 1 ;;
    esac
done
SCENE=src/assets/robots/unitree_g1/xmls/scene_two_g1_coop_$SCENARIO.xml
YAML="$REPO/deploy/robots/g1/nmpc/scenarios/$SCENARIO.yaml"
if [ ! -f "$REPO/$SCENE" ] || [ ! -f "$YAML" ]; then
    echo "Missing $YAML or $SCENE (run simulate/scripts/make_coop_scene.py $YAML)"
    exit 1
fi
TSIM=$(awk '/^tsim:/ {print $2}' "$YAML")       # run length of the scenario [s]
# A paused reference (scenario reference_pause) may make the run up to max_extra_s longer (default 60 s).
if grep -q "^reference_pause:" "$YAML"; then
    EXTRA=$(grep "^reference_pause:" "$YAML" | sed -n 's/.*max_extra_s: *\([0-9.]*\).*/\1/p')
    TSIM=$(awk -v a="$TSIM" -v b="${EXTRA:-60}" 'BEGIN {printf "%d", a + b + 0.5}')
fi
SHM_FILE=/dev/shm/multi_g1_sim_data_ipc_v5
# Never next to real robots: the cleanup stops every g1_ctrl, and both sets would share the robot
# a/b shared memory. Refuse if a g1_ctrl or a coordinator already runs on this PC.
if pgrep -x g1_ctrl > /dev/null || pgrep -x g1_coop_nmpc > /dev/null; then
    echo "A g1_ctrl or g1_coop_nmpc is already running on this PC (real robots?): not starting the simulation."
    exit 1
fi
# The real OptiTrack bridge sends to the same UDP port as sim_mocap: the coordinator would get both.
# (Linux keeps 15 characters of a program name: multi_mocap_bridge -> multi_mocap_bri)
# Mocap senders on the UDP port besides sim_mocap: the real bridge, or replays of a recording.
NSRC=$(( $(pgrep -x multi_mocap_bri | wc -l) + $(pgrep -f "python3.*coop_mocap_replay.py" | wc -l) ))
if [ -z "$REAL_MOCAP" ] && [ "$NSRC" -gt 0 ]; then
    echo "A mocap bridge or replay is sending on the mocap port: stop it first (the coordinator would"
    echo "get its poses mixed with the simulator's). Running (PID, program):"
    pgrep -a -x multi_mocap_bri; pgrep -af "python3.*coop_mocap_replay.py" | cut -c1-100
    exit 1
fi
if [ -n "$REAL_MOCAP" ] && [ "$NSRC" -ne 1 ]; then
    echo "Real mocap needs exactly one source (the bridge or one replay), found $NSRC."
    exit 1
fi
INPUT="$SIM_BUILD/sim_test_input"
XVFB_PID=""
mkdir -p "$OUT"

cleanup() {
    echo "Stopping everything..."
    pkill -INT -u "$USER" -x g1_coop_nmpc
    sleep 1
    pkill -u "$USER" -x g1_ctrl
    pkill -u "$USER" -x g1_shm_bridge
    pkill -u "$USER" -x sim_mocap
    pkill -u "$USER" -f "unitree_mujoco_multi -s"   # -f: Linux cuts process names to 15 characters
    pkill -u "$USER" -f "sleep 7201"
    [ -n "$XVFB_PID" ] && kill "$XVFB_PID" 2>/dev/null
}
trap cleanup EXIT

# 1. Simulator. Remove a stale block first, then wait for the new one.
rm -f "$SHM_FILE"
cd "$SIM_BUILD"
if [ -n "$HEADLESS" ]; then
    # A virtual screen for the viewer. Software OpenGL would take every core to draw it and
    # slow the NMPC solves 2x: LP_NUM_THREADS limits Mesa's llvmpipe renderer to 2 threads.
    Xvfb :97 -screen 0 1280x800x24 > /dev/null 2>&1 &
    XVFB_PID=$!
    sleep 1
    DISPLAY=:97 LP_NUM_THREADS=2 ./unitree_mujoco_multi -s "$SCENE" > "$OUT/simulator.log" 2>&1 &
else
    ./unitree_mujoco_multi -s "$SCENE" > "$OUT/simulator.log" 2>&1 &
fi
until [ -e "$SHM_FILE" ]; do sleep 0.1; done
sleep 2
# The simulator as motion capture (Mocap_Est UDP packets: G1_A, G1_B, Payload), as on hardware.
[ -z "$REAL_MOCAP" ] && ./sim_mocap 15000 120 "$REPO/$SCENE" > "$OUT/sim_mocap.log" 2>&1 &   # the scene: its obstacle posts as Obstacle_1..

# 2. Per robot: a network namespace with the bridge and g1_ctrl inside (they talk DDS over lo).
#    "sleep 7201 |" gives g1_ctrl a quiet keyboard input that never ends.
for ROBOT in a b; do
    SLOT=0; [ "$ROBOT" == "b" ] && SLOT=1
    unshare -rn bash -c "
        ip link set lo up && ip link set lo multicast on
        cd '$SIM_BUILD' && ./g1_shm_bridge $SLOT lo > '$OUT/bridge_$ROBOT.log' 2>&1 &
        cd '$DEPLOY_BUILD' && sleep 7201 | ./g1_ctrl --network lo --robot $ROBOT > '$OUT/g1_ctrl_$ROBOT.log' 2>&1
    " &
done
sleep 5

# 3. Coordinator (default namespace: it only uses shared memory).
cd "$DEPLOY_BUILD"
./g1_coop_nmpc --scenario "$SCENARIO" "${COORD_ARGS[@]}" > "$OUT/coordinator.log" 2>&1 &
sleep 5

# 4. The button sequence an operator would press (one gamepad drives both robots).
"$INPUT" press LT+up;  sleep 3     # FixStand
"$INPUT" bands_lower;  sleep 3     # lower the bands: feet on the ground, bands still holding
"$INPUT" press RT+A;   sleep 3     # Velocity (standing, zero sticks)
"$INPUT" bands_off;    sleep 3     # the policy balances alone
"$INPUT" press up;     sleep 4     # carry pose (the policy's up preset), no NMPC: palms under the box
"$INPUT" press RB+X;   sleep 4     # CoopNMPC: the hands stay; the coordinator holds the carry pose
"$INPUT" press RB+A                # start: stand released, tape stuck, zeroing, then the NMPC for TSIM s
# Safety tests (coop_safety_tests.sh): shell lines run during the run (from the start on) and after it.
[ -n "$COOP_TEST_DURING" ] && ( source "$COOP_TEST_DURING" ) &
# Wait until the coordinator has finished the run (its summary line), refused the start, or exited,
# at most TSIM + 40 s (TSIM includes a paused reference's extra time).
for ((i = 0; i < (TSIM + 40) * 2; i++)); do
    grep -q "^Solved" "$OUT/coordinator.log" && break
    grep -q "NO START" "$OUT/coordinator.log" && break
    pgrep -u "$USER" -x g1_coop_nmpc > /dev/null || break
    sleep 0.5
done
sleep 2
grep -E "Solved|final payload|Log:|NO START" "$OUT/coordinator.log"
[ -n "$COOP_TEST_AFTER" ] && source "$COOP_TEST_AFTER"
echo "Program output in $OUT"
