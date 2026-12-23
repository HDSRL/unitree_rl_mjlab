#!/bin/bash
# Re-run (2026-12-20): the duck pair with a solid bar (make_coop_scene.py --video --solid-bars) and the forest pair
# (sim_mocap now skips posts when there are more than 5).
S="$(cd "$(dirname "$0")" && pwd)"
waitclean() {
    for i in $(seq 90); do
        pgrep -x g1_ctrl >/dev/null || pgrep -x g1_coop_nmpc >/dev/null || pgrep -f "unitree_mujoco_multi -s" >/dev/null || { sleep 3; return 0; }
        sleep 1
    done
    echo "processes still running after 90 s: stopping"; exit 1
}
clip() { waitclean; echo "=== $1 ($(date +%H:%M))"; "$S/record_coop_sim.sh" "$@" 2>&1 | grep -v "Exception\|Traceback\|File \"\|OpenGL\|^  \|EGLError"; }
clip cbf_duck_all stage7_duck -- --tag all_solid
clip cbf_duck_noII stage7_duck -- --solver abl/abl_dII --tag noII_solid
SPEED=2 clip baseline_forest_ours forest -- --tag ours
SPEED=2 clip baseline_forest_cbfqp forest -- --solver abl/abl_dall --qp abl/abl_qpfull_qp --qp-iters 1 --tag cbfqp
waitclean
echo "=== done ($(date +%H:%M))"
