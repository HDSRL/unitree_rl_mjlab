#!/bin/bash
# All RA-L ablation clips, one closed-loop MuJoCo run at a time (SIMULATION ONLY), rendered offline.
#   simulate/scripts/record_ablation_clips.sh        (videos/ablations/*.mp4, logs in deploy/robots/g1/log/coop_nmpc)
# Solver variants: deploy/robots/g1/build/abl (nmpc/ablation/run_ablations.sh build).
S="$(cd "$(dirname "$0")" && pwd)"
waitclean() {   # the previous run's processes must be gone (coop_nmpc_sim_test.sh refuses otherwise)
    for i in $(seq 90); do
        pgrep -x g1_ctrl >/dev/null || pgrep -x g1_coop_nmpc >/dev/null || pgrep -f "unitree_mujoco_multi -s" >/dev/null || { sleep 3; return 0; }
        sleep 1
    done
    echo "processes still running after 90 s: stopping"; exit 1
}
clip() { waitclean; echo "=== $1 ($(date +%H:%M))"; "$S/record_coop_sim.sh" "$@" 2>&1 | grep -v "Exception\|Traceback\|File \"\|OpenGL\|^  \|EGLError"; }

# The all-CBF duck clip was run first (test); re-render it with the final camera
V="$S/../../videos/ablations"
nice -n 19 python3 "$S/render_qpos_video.py" "$S/../../src/assets/robots/unitree_g1/xmls/scene_two_g1_coop_stage7_duck.xml" \
    "$V/cbf_duck_all.qpos" "$V/cbf_duck_all.mp4" 2>&1 | grep wrote
# CBF ablation: payload barrier (Type II) on / off, ducking under the bar
clip cbf_duck_noII stage7_duck -- --solver abl/abl_dII --tag noII
# Comparison with the layered baseline (zero-horizon CBF-QP + MPC without barriers), forest
clip baseline_forest_ours forest -- --tag ours
clip baseline_forest_cbfqp forest -- --solver abl/abl_dall --qp abl/abl_qpfull_qp --qp-iters 1 --tag cbfqp
# Communication delay, advisor path
clip delay_advisor_0ms advisor -- --tag d0
clip delay_advisor_300ms advisor -- --cmd-delay 3 --tag d300
# Unmodeled payload mass, figure 8 (130 s: rendered at 2x)
SPEED=2 clip mass_eight_2kg mass_eight_2kg
SPEED=2 clip mass_eight_8kg mass_eight_8kg
clip mass_eight_10kg mass_eight_10kg
waitclean
echo "=== all clips done ($(date +%H:%M))"
