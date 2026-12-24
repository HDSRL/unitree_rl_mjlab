#!/bin/bash
# Rerun of the CBF-QP (kinematic coordination + one-step CBF-QP) on layouts 21-40, everything else as in stage 2 of
# record_final_comparison.sh (theta_max 15 deg QP, turn-rate limit 0.5 rad/s, pillars +8 cm in the CBFs), after the
# robot-side hand-position check was raised to 1.2 m in simulation (it froze robots in 11 of the first CBF-QP runs).
# Tag qponly_final2; the first run (qponly_final) is kept.
S="$(cd "$(dirname "$0")" && pwd)"
waitclean() {
    for i in $(seq 90); do
        pgrep -x g1_ctrl >/dev/null || pgrep -x g1_coop_nmpc >/dev/null || pgrep -f "unitree_mujoco_multi -s" >/dev/null || { sleep 3; return 0; }
        sleep 1
    done
    echo "processes still running after 90 s: stopping"; exit 1
}
for s in $(seq 21 40); do
    waitclean; echo "=== RF_s${s}_qponly_final2 ($(date +%H:%M))"
    NO_RENDER=1 "$S/record_coop_sim.sh" RF_s${s}_qponly_final2 rforest_s$s -- --qp abl/abl_qp_p15_qp --qp-iters 1 --cbfqp-only --dwz-max 0.5 --tag qponly_final2 2>&1 | grep -E "Solved|final payload|NO START|GRASP|COMMAND NOT.*stopped|NO GOOD"
    grep -hE "SAFETY" /tmp/coop_nmpc_RF_s${s}_qponly_final2/g1_ctrl_*.log 2>/dev/null | head -1
    echo "invalid commands: $(cat /tmp/coop_nmpc_RF_s${s}_qponly_final2/g1_ctrl_*.log 2>/dev/null | grep -c 'invalid command from the coordinator')"
done
waitclean
echo "=== done ($(date +%H:%M))"
