#!/bin/bash
# Delay ablation on the figure 8 of the mass ablation (mass_eight_2kg: stage10_eight with the 2 kg box), closed loop,
# nothing else running: each robot receives its NMPC commands d steps late (--cmd-delay d, d x 100 ms), 3 repeats per
# delay. No clip render during the batch (state saved: render_qpos_video.py afterwards). Tags eight_d<ms>_r<k>.
S="$(cd "$(dirname "$0")" && pwd)"
waitclean() {
    for i in $(seq 90); do
        pgrep -x g1_ctrl >/dev/null || pgrep -x g1_coop_nmpc >/dev/null || pgrep -f "unitree_mujoco_multi -s" >/dev/null || { sleep 3; return 0; }
        sleep 1
    done
    echo "processes still running after 90 s: stopping"; exit 1
}
for r in 1 2 3; do
    for d in 0 1 2 3 5; do
        waitclean; echo "=== eight_d${d}00_r$r ($(date +%H:%M))"
        NO_RENDER=1 "$S/record_coop_sim.sh" E8_d${d}00_r$r mass_eight_2kg -- --cmd-delay $d --tag eight_d${d}00_r$r 2>&1 \
            | grep -E "Solved|final payload|NO START|GRASP|COMMAND NOT.*stopped|NO GOOD"
        grep -hE "SAFETY" /tmp/coop_nmpc_E8_d${d}00_r$r/g1_ctrl_*.log 2>/dev/null | head -1
    done
done
waitclean
echo "=== done ($(date +%H:%M))"
