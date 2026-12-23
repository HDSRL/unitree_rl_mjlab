#!/bin/bash
# Re-render every RA-L ablation clip from its saved state log (videos/ablations/CLIP.qpos), no simulation:
#   simulate/scripts/render_ablation_clips.sh
# Each clip starts 0.5 s before the box is released onto the palms (from /tmp/coop_nmpc_CLIP/simulator.log).
cd "$(dirname "$0")/../.." || exit 1
X=src/assets/robots/unitree_g1/xmls
V=videos/ablations
render() {   # render CLIP SCENARIO [render options]
    local clip=$1 scen=$2; shift 2
    local rel st
    rel=$(sed -n 's/.*t = \([0-9.]*\) s: stand released.*/\1/p' "/tmp/coop_nmpc_$clip/simulator.log" | head -1)
    st=$(awk -v r="${rel:-0.5}" 'BEGIN {printf "%.2f", r - 0.5}')
    nice -n 19 python3 simulate/scripts/render_qpos_video.py "$X/scene_two_g1_coop_$scen.xml" "$V/$clip.qpos" "$V/$clip.mp4" \
        --start "$st" "$@" 2>&1 | grep wrote
}
DUCK_CAM="--offset 0.4 -2.1 0.45"   # low, along the bar: the gap (or the contact) between box and bar is visible
render cbf_duck_all stage7_duck $DUCK_CAM
render cbf_duck_noII stage7_duck $DUCK_CAM
render baseline_forest_ours forest --speed 2
render baseline_forest_cbfqp forest --speed 2
render delay_advisor_0ms advisor
render delay_advisor_300ms advisor
render mass_eight_2kg mass_eight_2kg --speed 2
render mass_eight_8kg mass_eight_8kg --speed 2
rel=$(sed -n 's/.*t = \([0-9.]*\) s: stand released.*/\1/p' /tmp/coop_nmpc_mass_eight_10kg/simulator.log | head -1)
render mass_eight_10kg mass_eight_10kg --end "$(awk -v r="$rel" 'BEGIN {print r + 25}')"
