#!/bin/bash
# RA-L ablations in CLOSED LOOP (MuJoCo, two walking G1s on the v2.5 policy), one run at a time, each also a clip.
#   simulate/scripts/record_closed_loop_ablations.sh
# Logs: deploy/robots/g1/log/coop_nmpc/sim_<scenario>_<tag>_*.csv; clips: videos/ablations/<clip>.mp4.
# Already recorded (record_ablation_clips*.sh): forest ours / cbfqp, duck all / noII, advisor 0 / 300 ms, mass.
S="$(cd "$(dirname "$0")" && pwd)"
waitclean() {
    for i in $(seq 90); do
        pgrep -x g1_ctrl >/dev/null || pgrep -x g1_coop_nmpc >/dev/null || pgrep -f "unitree_mujoco_multi -s" >/dev/null || { sleep 3; return 0; }
        sleep 1
    done
    echo "processes still running after 90 s: stopping"; exit 1
}
clip() { waitclean; echo "=== $1 ($(date +%H:%M))"; "$S/record_coop_sim.sh" "$@" 2>&1 | grep -v "Exception\|Traceback\|File \"\|OpenGL\|^  \|EGLError"; }

# A. obstacle slots (K = 6 is baseline_forest_ours)
for K in 0 2 10 14; do SPEED=2 clip A_forest_K$K forest -- --solver abl/abl_K$K --tag K$K; done
# E. delay (0 and 300 ms recorded)
clip E_advisor_100ms advisor -- --cmd-delay 1 --tag d100
clip E_advisor_200ms advisor -- --cmd-delay 2 --tag d200
# D. barrier types on the three-obstacle hardware scenario (duck noII recorded)
for v in full dII dIV dVo dVI; do
    if [ $v = full ]; then SPEED=2 clip D_stage9_full stage9_here -- --tag full
    else SPEED=2 clip D_stage9_$v stage9_here -- --solver abl/abl_$v --tag $v; fi
done
# B. payload pieces, slalom (also F: ours vs CBF-QP on a second scenario)
SPEED=2 clip B_slalom_nominal4 slalom -- --tag nominal4
for g in 1x1 2x1 3x2 4x2; do SPEED=2 clip B_slalom_S$g slalom -- --solver abl/abl_S$g --tag S$g; done
SPEED=2 clip F_slalom_cbfqp slalom -- --solver abl/abl_dall --qp abl/abl_qpfull_qp --qp-iters 1 --tag cbfqp
# C. horizon (N = 20 is baseline_forest_ours)
for N in 5 10 15 30; do SPEED=2 clip C_forest_N$N forest -- --solver abl/abl_N$N --tag N$N; done
waitclean
echo "=== all done ($(date +%H:%M))"
