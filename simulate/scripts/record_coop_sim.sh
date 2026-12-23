#!/bin/bash
# Record one coop sim run as a video (RA-L ablation clips). SIMULATION ONLY.
#   simulate/scripts/record_coop_sim.sh CLIP SCENARIO [-- COORDINATOR OPTIONS]
# Runs the full unattended sim run (coop_nmpc_sim_test.sh) with the simulator logging its state, then renders
# videos/ablations/CLIP.mp4 at the repo root offline (SPEED=2 env: twice as fast).
# The scene should be generated with the video camera: make_coop_scene.py --video SCENARIO.yaml
# Example: record_coop_sim.sh baseline_qp_forest forest -- --solver abl/abl_dall --qp abl/abl_qpfull_qp --qp-iters 5
CLIP="${1:?Usage: $0 CLIP SCENARIO [-- COORDINATOR OPTIONS]}"
SCEN="${2:?Usage: $0 CLIP SCENARIO [-- COORDINATOR OPTIONS]}"
shift 2
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
OUTDIR="$REPO/videos/ablations"
mkdir -p "$OUTDIR"
VID="$OUTDIR/$CLIP.mp4"
LOGDIR="/tmp/coop_nmpc_$CLIP"

# The simulator logs its state at 30 Hz (COOP_QPOS_LOG); the clip is rendered offline afterwards
# (render_qpos_video.py, offscreen EGL): no screen needed, works with the screen locked.
QPOS="$OUTDIR/$CLIP.qpos"
rm -f "$QPOS"
COOP_QPOS_LOG="$QPOS" "$REPO/simulate/scripts/coop_nmpc_sim_test.sh" --scenario "$SCEN" --out "$LOGDIR" "$@" > "$OUTDIR/$CLIP.txt" 2>&1
grep -E "Solved|final payload|NO START" "$OUTDIR/$CLIP.txt" | head -3
grep -hE "SAFETY|GRASP CONSTRAINTS|COMMAND NOT SENT|CBF-QP failed" "$LOGDIR"/*.log 2>/dev/null | head -3
SCENE_XML="$REPO/src/assets/robots/unitree_g1/xmls/scene_two_g1_coop_$SCEN.xml"
# start the clip 0.5 s before the box is released onto the palms (the run starts ~1 s later): no setup phase
REL=$(sed -n 's/.*t = \([0-9.]*\) s: stand released.*/\1/p' "$LOGDIR/simulator.log" | head -1)
START=$(awk -v r="${REL:-0.5}" 'BEGIN {printf "%.2f", r - 0.5}')
[ -n "$NO_RENDER" ] && { echo "NO_RENDER: state saved in $QPOS, clip not rendered"; exit 0; }
nice -n 19 python3 "$REPO/simulate/scripts/render_qpos_video.py" "$SCENE_XML" "$QPOS" "$VID" --start "$START" ${SPEED:+--speed $SPEED} ${END_AFTER:+--end $(awk -v s="$START" -v e="$END_AFTER" 'BEGIN {print s + e}')}
