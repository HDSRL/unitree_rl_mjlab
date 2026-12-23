#!/bin/bash
# Part 2 (2026-12-20): baselines again (CBF-QP with 1 and 5 linearizations, new columns) and the horizon on the
# obstacle scenarios. Same conventions as run_ablations.sh.
G1="$(cd "$(dirname "$0")/../.." && pwd)"; B="$G1/build"; RES="$G1/log/coop_ablation"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; CORE=6
cd "$B/abl" || exit 1
run() { local study=$1 tag=$2 solver=$3 scen=$4; shift 4
    taskset -c $CORE "$B/coop_ablation" --solver "$solver" --scenario "$scen" --tag "${study}_${tag}" \
        --out "$RES/results_${study}.csv" "$@" 2>&1 | grep "^\[" || echo "FAILED $study $tag $scen"; }
echo "=== F: baselines $(date +%H:%M)"
for scen in advisor forest corner slalom stage9_here stage6_over_back stage7_duck stage10_eight; do
    run baseline nmpc_cbf abl_base $scen
    run baseline cbf_first_step abl_cbf1 $scen
    run baseline mpc_plus_cbfqp abl_dall $scen --qp abl_qpfull_qp --qp-iters 1
    run baseline mpc_plus_cbfqp_exact abl_dall $scen --qp abl_qpfull_qp --qp-iters 5
done
echo "=== C2: horizon, obstacle scenarios $(date +%H:%M)"
for scen in slalom stage9_here stage6_over_back stage7_duck; do
    for N in 5 10 15 30 40; do run horizon N$N abl_N$N $scen; done
    run horizon N20 abl_base $scen
done
echo "=== part 2 done $(date +%H:%M)"
