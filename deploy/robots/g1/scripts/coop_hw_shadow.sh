#!/bin/bash
# HARDWARE, SHADOW: the full coordinator on the real robots and OptiTrack, but the robots only hold
# once the box is on: nothing walks, the hands stay at the taped grasp. The coordinator measures,
# solves, checks and logs as in a real run, and reports the first command ("ok" = frames and
# calibration consistent). Run it before coop_hw_run.sh, for every new setup or calibration.
#
# Before: two_g1_hw_netns.sh up ..., run_g1_ctrl.sh a / b, the mocap bridge (coop_hw_mocap_check.sh).
#   deploy/robots/g1/scripts/coop_hw_shadow.sh SCENARIO
# Then on the remotes: both robots FixStand -> Velocity (standing), RB + X (CoopNMPC: hands go to the
# carry pose). Place and tape the box. RB + A: zeroing (1 s), then the shadow run. L2 + B stops both.
# Log: deploy/robots/g1/log/coop_nmpc/hw_SCENARIO_shadow_<date>.csv
G1_DIR="$(cd "$(dirname "$0")/.." && pwd)"
SCENARIO="${1:?Usage: $0 SCENARIO   (a file in deploy/robots/g1/nmpc/scenarios, without .yaml)}"
source "$G1_DIR/scripts/coop_hw_common.sh"
LOG_FILE="$LOG_DIR/coop_hw_shadow_${SCENARIO}_$(date +%Y-%m-%d_%H-%M-%S).txt"
cd "$G1_DIR/build"
stdbuf -oL -eL ./g1_coop_nmpc --hardware --shadow --scenario "$SCENARIO" 2>&1 | tee -i "$LOG_FILE"
echo "Terminal output saved to $LOG_FILE"
