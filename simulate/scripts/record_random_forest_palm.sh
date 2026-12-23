#!/bin/bash
# Ours with a tighter palm-orientation limit (theta_max), on given random-forest layouts, closed loop, no clip render.
#   simulate/scripts/record_random_forest_palm.sh DEG SEED [SEED ...]     (solver build/abl/abl_palmDEG)
S="$(cd "$(dirname "$0")" && pwd)"
DEG=$1; shift
waitclean() {
    for i in $(seq 90); do
        pgrep -x g1_ctrl >/dev/null || pgrep -x g1_coop_nmpc >/dev/null || pgrep -f "unitree_mujoco_multi -s" >/dev/null || { sleep 3; return 0; }
        sleep 1
    done
    echo "processes still running after 90 s: stopping"; exit 1
}
for s in "$@"; do
    waitclean; echo "=== RF_s${s}_ours_p${DEG} ($(date +%H:%M))"
    NO_RENDER=1 "$S/record_coop_sim.sh" RF_s${s}_ours_p${DEG} rforest_s$s -- --solver abl/abl_palm$DEG --tag ours_p$DEG 2>&1 | grep -E "Solved|final payload|NO START|GRASP|COMMAND NOT|NO GOOD"
    grep -hE "SAFETY" /tmp/coop_nmpc_RF_s${s}_ours_p${DEG}/g1_ctrl_*.log 2>/dev/null | head -1
done
waitclean
echo "=== done ($(date +%H:%M))"
