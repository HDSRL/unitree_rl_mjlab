#!/bin/bash
# Two more baselines (2026-12-22), slalom + forest, closed loop, each also a clip:
#   kim:    high-level CBF-QP -> safe payload reference -> NMPC without barriers (Kim et al. layered structure)
#   qponly: nominal tracking controller + CBF-QP, no NMPC (pure reactive)
S="$(cd "$(dirname "$0")" && pwd)"
waitclean() {
    for i in $(seq 90); do
        pgrep -x g1_ctrl >/dev/null || pgrep -x g1_coop_nmpc >/dev/null || pgrep -f "unitree_mujoco_multi -s" >/dev/null || { sleep 3; return 0; }
        sleep 1
    done
    echo "processes still running after 90 s: stopping"; exit 1
}
clip() { waitclean; echo "=== $1 ($(date +%H:%M))"; "$S/record_coop_sim.sh" "$@" 2>&1 | grep -v "Exception\|Traceback\|File \"\|OpenGL\|^  \|EGLError"; }
for scen in slalom forest; do
    SPEED=2 clip F_${scen}_kim $scen -- --solver abl/abl_dall --qp abl/abl_qpfull_qp --qp-iters 1 --kim-layered --tag kim
    SPEED=2 clip F_${scen}_qponly $scen -- --qp abl/abl_qpfull_qp --qp-iters 1 --cbfqp-only --tag qponly
done
waitclean
echo "=== done ($(date +%H:%M))"
