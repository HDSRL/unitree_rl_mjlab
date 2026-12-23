#!/bin/bash
# Advisor's plan (2026-12-22), closed loop, no clip render:
#  1. ours with the turn-rate limit (|dwz| <= 0.5 rad/s per step) and theta_max 15 / 20 deg on layouts 1-20;
#     pick the theta with more successes (tie: lower mean RMS of the successful runs)
#  2. 20 new layouts (seeds 21-40, pillars +8 cm in the CBFs): ours and CBF-QP only with the same limits
#     (theta, turn-rate limit; the QP gets --dwz-max 0.5)
S="$(cd "$(dirname "$0")" && pwd)"
G1="$S/../../deploy/robots/g1"
waitclean() {
    for i in $(seq 90); do
        pgrep -x g1_ctrl >/dev/null || pgrep -x g1_coop_nmpc >/dev/null || pgrep -f "unitree_mujoco_multi -s" >/dev/null || { sleep 3; return 0; }
        sleep 1
    done
    echo "processes still running after 90 s: stopping"; exit 1
}
run() {   # run CLIP SCENARIO [coordinator options]
    waitclean; echo "=== $1 ($(date +%H:%M))"
    local c=$1; shift
    NO_RENDER=1 "$S/record_coop_sim.sh" "$c" "$@" 2>&1 | grep -E "Solved|final payload|NO START|GRASP|COMMAND NOT.*stopped|NO GOOD"
    grep -hE "SAFETY" /tmp/coop_nmpc_$c/g1_ctrl_*.log 2>/dev/null | head -1
}
echo "##### stage 1 ($(date +%H:%M))"
for th in 15 20; do
    for s in $(seq 1 20); do run RF_s${s}_ours_p${th}dwz rforest_s$s -- --solver abl/abl_p${th}_dwz --tag ours_p${th}dwz; done
done
waitclean
cd "$G1"
R15=$(nice -n 19 python3 nmpc/ablation/rf_success.py ours _p15dwz $(seq 1 20) 2>/dev/null)
R20=$(nice -n 19 python3 nmpc/ablation/rf_success.py ours _p20dwz $(seq 1 20) 2>/dev/null)
echo "stage 1 result (successes, mean RMS of successes, runs): 15 deg: $R15 | 20 deg: $R20"
TH=$(python3 -c "
a='$R15'.split(); b='$R20'.split()
print(15 if (int(a[0]), -float(a[1])) >= (int(b[0]), -float(b[1])) else 20)")
echo "##### stage 2 with theta_max = $TH deg ($(date +%H:%M))"
python3 nmpc/ablation/make_random_forest.py --inflate 0.08 $(seq 21 40) | tail -1
cd "$S/../.."
for s in $(seq 21 40); do
    run RF_s${s}_ours_final rforest_s$s -- --solver abl/abl_p${TH}_dwz --tag ours_final
    run RF_s${s}_qponly_final rforest_s$s -- --qp abl/abl_qp_p${TH}_qp --qp-iters 1 --cbfqp-only --dwz-max 0.5 --tag qponly_final
done
waitclean
echo "theta_max chosen: $TH" > "$G1/log/coop_ablation/random_forest/final_theta.txt"
echo "##### done ($(date +%H:%M))"
