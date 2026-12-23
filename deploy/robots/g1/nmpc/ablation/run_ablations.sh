#!/bin/bash
# RA-L ablations (branch ablations_ral), no robots, no simulator: builds the solver variants, then runs every
# --ideal ablation one after another on one pinned CPU core (clean solve times).
#   deploy/robots/g1/nmpc/ablation/run_ablations.sh [build|run|all]   (default all)
# Solvers: deploy/robots/g1/build/abl/abl_*.so (variants.txt there). Results: one CSV per study in
# deploy/robots/g1/log/coop_ablation/results_<study>.csv; per-step logs next to them.

MODE="${1:-all}"
G1="$(cd "$(dirname "$0")/../.." && pwd)"
B="$G1/build"
ABL="$B/abl"
RES="$G1/log/coop_ablation"
mkdir -p "$RES"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1   # MA57 with threaded BLAS was 2x slower (coop-nmpc notes)
CORE=6

if [ "$MODE" = build ] || [ "$MODE" = all ]; then
    echo "=== build $(date +%H:%M)"
    cd "$ABL" || exit 1
    # six formulation programs at a time (each gcc -O3 on 30-50 MB of C needs a few GB)
    xargs -P 6 -L 1 sh -c 'n=$0; if [ -f "${n}_funcs.so" ] || [ -f "${n}_qp.so" ]; then echo "have $n"; exit 0; fi;
        ../g1_coop_nmpc_formulation --name "$n" "$@" > "build_$n.log" 2>&1 && echo "OK $n" || echo "FAIL $n"' < variants.txt
    # the deployed solver under its own name in this folder
    cp -n "$B/g1_coop_nmpc_nlp.so" abl_base_nlp.so; cp -n "$B/g1_coop_nmpc_funcs.so" abl_base_funcs.so
    echo "=== build done $(date +%H:%M)"
fi
[ "$MODE" = build ] && exit 0

cd "$ABL" || exit 1
run() {   # run STUDY TAG SOLVER SCENARIO [options]
    local study=$1 tag=$2 solver=$3 scen=$4; shift 4
    if [ ! -f "${solver}_nlp.so" ]; then echo "skip $tag/$scen: no $solver"; return; fi
    taskset -c $CORE "$B/coop_ablation" --solver "$solver" --scenario "$scen" --tag "${study}_${tag}" \
        --out "$RES/results_${study}.csv" "$@" 2>&1 | grep "^\[" || echo "FAILED $study $tag $scen"
}

echo "=== A: obstacle slots (number of obstacle CBFs) $(date +%H:%M)"
for scen in forest advisor; do
    for K in 0 1 2 4 8 10 14; do run obstacles K$K abl_K$K $scen; done
    run obstacles K6 abl_base $scen
done
# converged solves (IPOPT to tol 1e-6, at most 100 iterations): the cost of a full solve per obstacle count
for K in 0 2 4 8 10 14; do run obstacles_conv K$K abl_K$K forest --iters 100 --tol 1e-6; done
run obstacles_conv K6 abl_base forest --iters 100 --tol 1e-6

echo "=== B: payload pieces $(date +%H:%M)"
for scen in advisor forest slalom corner; do
    run spheres nominal4 abl_base $scen
    for S in 1x1 2x1 2x2 3x2 4x2 4x3; do run spheres S$S abl_S$S $scen; done
done

echo "=== C: horizon $(date +%H:%M)"
for scen in advisor forest corner stage10_eight; do
    for N in 5 10 15 30 40; do run horizon N$N abl_N$N $scen; done
    run horizon N20 abl_base $scen
done
for N in 5 10 15 30 40; do run horizon_conv N$N abl_N$N advisor --iters 100 --tol 1e-6; done
run horizon_conv N20 abl_base advisor --iters 100 --tol 1e-6

echo "=== D: drop one barrier type $(date +%H:%M)"
for scen in advisor forest corner slalom stage9_here stage6_over_back stage7_duck stage10_eight; do
    run drop full abl_base $scen
    for d in I II III IV Vo Vb VI all; do run drop no$d abl_d$d $scen; done
done

echo "=== F: baselines $(date +%H:%M)"
for scen in advisor forest corner slalom stage9_here stage6_over_back stage7_duck stage10_eight; do
    run baseline nmpc_cbf abl_base $scen
    run baseline cbf_first_step abl_cbf1 $scen
    run baseline mpc_plus_cbfqp abl_dall $scen --qp abl_qpfull_qp
done

echo "=== E: command latency and loss $(date +%H:%M)"
for scen in advisor stage10_eight forest; do
    run latency ideal abl_base $scen
    run latency d0 abl_base $scen --delay-max 0
    for d in 1 2 3 5; do run latency d$d abl_base $scen --delay $d; done
    for D in 2 5 10; do
        for p in 0 0.5; do
            for s in 1 2 3; do run latency D${D}_p${p}_s$s abl_base $scen --delay-max $D --loss $p --seed $s; done
        done
    done
done
echo "=== all done $(date +%H:%M)"
