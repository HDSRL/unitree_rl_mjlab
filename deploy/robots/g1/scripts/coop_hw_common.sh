#!/bin/bash
# Checks shared by coop_hw_shadow.sh and coop_hw_run.sh (sourced, not run).
if [ "$(id -u)" -eq 0 ]; then
    echo "Run without sudo (the coordinator shares memory with both g1_ctrl, which run as you)."
    exit 1
fi
if [ ! -f "$G1_DIR/nmpc/scenarios/$SCENARIO.yaml" ]; then
    echo "No scenario $G1_DIR/nmpc/scenarios/$SCENARIO.yaml"
    exit 1
fi
PROBLEMS=""
for ns in g1a g1b; do
    ip netns list | grep -qw "$ns" || PROBLEMS="$PROBLEMS\n  - no network namespace $ns: sudo deploy/robots/g1/scripts/two_g1_hw_netns.sh up <adapter_a> <adapter_b>"
done
NCTRL=$(pgrep -x g1_ctrl | wc -l)
[ "$NCTRL" -eq 2 ] || PROBLEMS="$PROBLEMS\n  - $NCTRL g1_ctrl running, need 2: run_g1_ctrl.sh a eth_g1a / run_g1_ctrl.sh b eth_g1b"
# (Linux keeps 15 characters of a program name: multi_mocap_bridge -> multi_mocap_bri)
pgrep -x multi_mocap_bri > /dev/null || PROBLEMS="$PROBLEMS\n  - no multi_mocap_bridge: ./multi_mocap_bridge <motive_ip>:3883 127.0.0.1 15000 120 G1_a G1_b payload"
if [ -n "$PROBLEMS" ]; then
    echo -e "Not ready:$PROBLEMS"
    exit 1
fi
if pgrep -x unitree_mujoco_multi > /dev/null || pgrep -x sim_mocap > /dev/null; then
    echo "The simulator or sim_mocap is running on this PC: stop it (its mocap packets use the same port)."
    exit 1
fi
LOG_DIR="$G1_DIR/log/terminal"
mkdir -p "$LOG_DIR"
