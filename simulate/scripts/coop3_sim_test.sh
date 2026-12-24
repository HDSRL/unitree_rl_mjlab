#!/bin/bash
# Three G1s carrying a triangular board, closed loop in MuJoCo (3-robot milestone). SIMULATION ONLY.
#   simulate/scripts/coop3_sim_test.sh --scenario NAME [--hold S] [--out DIR] [-- COORDINATOR OPTIONS]
# Like coop_nmpc_sim_test.sh with the 3-robot builds: unitree_mujoco_multi3 (scene scene_three_g1_coop_NAME.xml from
# make_coop3_scene.py), one network namespace per robot with g1_shm_bridge3 + g1_ctrl3 (--robot a | b | c), and the
# 3-robot coordinator g1_coop3_sim. All of them use their own shared-memory blocks (..._r3), never the two-robot ones.
# --hold S: no coordinator; stand up, carry pose, the board taped on, hold it S seconds (the simulator checkpoint).
# COOP_QPOS_LOG=FILE (environment): the simulator saves its state for an offline video (render_qpos_video.py).
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
SIM_BUILD="$REPO/simulate/build"
DEPLOY_BUILD="$REPO/deploy/robots/g1/build"
SCENARIO=stage10_eight
HOLD=""
OUT="/tmp/coop3_$(date +%Y-%m-%d_%H-%M-%S)"
COORD_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --scenario) SCENARIO="$2"; shift 2 ;;
        --hold)     HOLD="$2"; shift 2 ;;
        --out)      OUT="$2"; shift 2 ;;
        --)         shift; COORD_ARGS=("$@"); break ;;
        *) echo "Usage: $0 --scenario NAME [--hold S] [--out DIR] [-- COORDINATOR OPTIONS]"; exit 1 ;;
    esac
done
SCENE=src/assets/robots/unitree_g1/xmls/scene_three_g1_coop_$SCENARIO.xml
YAML="$REPO/deploy/robots/g1/nmpc/scenarios/$SCENARIO.yaml"
[ -f "$REPO/$SCENE" ] && [ -f "$YAML" ] || { echo "Missing $YAML or $SCENE (run simulate/scripts/make_coop3_scene.py $YAML)"; exit 1; }
TSIM=$(awk '/^tsim:/ {print $2}' "$YAML")
SHM_FILE=/dev/shm/multi_g1_sim_data_ipc_v5_r3
# Never next to real robots or another simulation.
if pgrep -x g1_ctrl > /dev/null || pgrep -x g1_ctrl3 > /dev/null || pgrep -x g1_coop_nmpc > /dev/null || pgrep -x g1_coop3_sim > /dev/null; then
    echo "A g1_ctrl / coordinator is already running on this PC: not starting."
    exit 1
fi
INPUT="$SIM_BUILD/sim_test_input3"
mkdir -p "$OUT"

cleanup() {
    echo "Stopping everything..."
    pkill -INT -u "$USER" -x g1_coop3_sim
    sleep 1
    pkill -u "$USER" -x g1_ctrl3
    pkill -u "$USER" -x g1_shm_bridge3
    pkill -u "$USER" -f "unitree_mujoco_multi3 -s"
    pkill -u "$USER" -f "sleep 7203"
}
trap cleanup EXIT

# 1. Simulator (its own block; remove a stale one first)
rm -f "$SHM_FILE"
cd "$SIM_BUILD"
./unitree_mujoco_multi3 -s "$SCENE" > "$OUT/simulator.log" 2>&1 &
until [ -e "$SHM_FILE" ]; do sleep 0.1; done
sleep 2

# 2. Per robot: a network namespace with the bridge and the controller (DDS over lo)
SLOT=0
for ROBOT in a b c; do
    unshare -rn bash -c "
        ip link set lo up && ip link set lo multicast on
        cd '$SIM_BUILD' && ./g1_shm_bridge3 $SLOT lo > '$OUT/bridge_$ROBOT.log' 2>&1 &
        cd '$DEPLOY_BUILD' && sleep 7203 | ./g1_ctrl3 --network lo --robot $ROBOT > '$OUT/g1_ctrl_$ROBOT.log' 2>&1
    " &
    SLOT=$((SLOT + 1))
done
sleep 6

# 3. Coordinator (unless the hold checkpoint)
if [ -z "$HOLD" ]; then
    cd "$DEPLOY_BUILD"
    # single-threaded BLAS: threaded BLAS made IPOPT 2x slower (as g1_coop_nmpc, which re-execs itself with it)
    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ./g1_coop3_sim --scenario "$SCENARIO" "${COORD_ARGS[@]}" > "$OUT/coordinator.log" 2>&1 &
    sleep 3
fi

# 4. The operator's buttons (one gamepad drives all three robots)
"$INPUT" press LT+up;  sleep 3     # FixStand
"$INPUT" bands_lower;  sleep 3     # feet on the ground, bands still holding
"$INPUT" press RT+A;   sleep 3     # Velocity (standing)
"$INPUT" bands_off;    sleep 3     # the policy balances alone
"$INPUT" press up;     sleep 4     # carry pose (palms under the board)
if [ -n "$HOLD" ]; then
    "$INPUT" grasp                 # stand released, tape stuck: the robots hold the board
    sleep "$HOLD"
    grep -hE "SAFETY|Passive" "$OUT"/g1_ctrl_*.log | head -5
    echo "Program output in $OUT"
    exit 0
fi
"$INPUT" press RB+X;   sleep 4     # CoopNMPC: the coordinator holds the carry pose
"$INPUT" press RB+A                # start: stand released, tape stuck, then the NMPC
for ((i = 0; i < (TSIM + 40) * 2; i++)); do
    grep -q "^Solved" "$OUT/coordinator.log" && break
    pgrep -u "$USER" -x g1_coop3_sim > /dev/null || break
    sleep 0.5
done
sleep 2
grep -E "Solved|final payload|STOP|stopped" "$OUT/coordinator.log" | head -5
echo "Program output in $OUT"
