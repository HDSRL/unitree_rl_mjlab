#!/bin/bash
# Random forests: ours vs CBF-QP only (kinematic coordination + one-step CBF-QP), closed loop, no clip render.
#   simulate/scripts/record_random_forest.sh SEED [SEED ...]
S="$(cd "$(dirname "$0")" && pwd)"
waitclean() {
    for i in $(seq 90); do
        pgrep -x g1_ctrl >/dev/null || pgrep -x g1_coop_nmpc >/dev/null || pgrep -f "unitree_mujoco_multi -s" >/dev/null || { sleep 3; return 0; }
        sleep 1
    done
    echo "processes still running after 90 s: stopping"; exit 1
}
clip() { waitclean; echo "=== $1 ($(date +%H:%M))"; NO_RENDER=1 "$S/record_coop_sim.sh" "$@" 2>&1 | grep -E "Solved|final payload|NO START|SAFETY|GRASP|COMMAND NOT|NO GOOD"; }
for s in "$@"; do
    clip RF_s${s}_ours_i rforest_s$s -- --tag ours_i
    clip RF_s${s}_qponly_i rforest_s$s -- --qp abl/abl_qpfull_qp --qp-iters 1 --cbfqp-only --tag qponly_i
done
waitclean
echo "=== done ($(date +%H:%M))"
