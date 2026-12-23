#!/bin/bash
# Repeats (2026-12-20 22:45): K=2 (the first run lost sim mocap during my CPU-heavy post-processing) and the delay
# study 3x per level (run-to-run variability). Nothing else may run meanwhile.
S="$(cd "$(dirname "$0")" && pwd)"
waitclean() {
    for i in $(seq 90); do
        pgrep -x g1_ctrl >/dev/null || pgrep -x g1_coop_nmpc >/dev/null || pgrep -f "unitree_mujoco_multi -s" >/dev/null || { sleep 3; return 0; }
        sleep 1
    done
    echo "processes still running after 90 s: stopping"; exit 1
}
clip() { waitclean; echo "=== $1 ($(date +%H:%M))"; "$S/record_coop_sim.sh" "$@" 2>&1 | grep -v "Exception\|Traceback\|File \"\|OpenGL\|^  \|EGLError"; }
SPEED=2 clip A_forest_K2 forest -- --solver abl/abl_K2 --tag K2
for r in 2 3 4; do
    for d in 0 1 2 3; do clip E_advisor_${d}00ms_r$r advisor -- --cmd-delay $d --tag d${d}00_r$r; done
done
waitclean
echo "=== done ($(date +%H:%M))"
