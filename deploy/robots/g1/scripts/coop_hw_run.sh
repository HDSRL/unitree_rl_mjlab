#!/bin/bash
# HARDWARE, REAL RUN: the NMPC drives both robots and the taped box. Asks for the safety checklist
# first. Run coop_hw_shadow.sh with the same scenario and setup before this one.
#   deploy/robots/g1/scripts/coop_hw_run.sh SCENARIO
# Then on the remotes as for the shadow run: FixStand -> Velocity, RB + X, place and tape the box,
# RB + A. L2 + B on either remote stops both robots (Passive).
# Log: deploy/robots/g1/log/coop_nmpc/hw_SCENARIO_<date>.csv
G1_DIR="$(cd "$(dirname "$0")/.." && pwd)"
SCENARIO="${1:?Usage: $0 SCENARIO   (a file in deploy/robots/g1/nmpc/scenarios, without .yaml)}"
source "$G1_DIR/scripts/coop_hw_common.sh"
LAST_SHADOW=$(ls -t "$G1_DIR"/log/terminal/coop_hw_shadow_"${SCENARIO}"_*.txt 2>/dev/null | head -1)
echo "Scenario: $SCENARIO"
if [ -n "$LAST_SHADOW" ]; then
    echo "Last shadow run of it: $(basename "$LAST_SHADOW")"
    grep -E "grasp zeroed|SHADOW first|NO START|NO GOOD|COMMAND NOT|VIOLATED" "$LAST_SHADOW" | head -4 | sed 's/^/  /'
else
    echo "WARNING: no shadow run of this scenario found (coop_hw_shadow.sh $SCENARIO)."
fi
echo
echo "Checklist:"
echo "  - both robots in their gantries / harnesses"
echo "  - one operator per remote, ready on L2 + B"
echo "  - shadow run of this scenario today: zeroing < 2 cm, first command ok"
echo "  - tape tested (tears at ~30 N), box taped, area clear"
read -r -p "Type yes to start the coordinator: " ANSWER
[ "$ANSWER" == "yes" ] || { echo "Not started."; exit 1; }
LOG_FILE="$LOG_DIR/coop_hw_run_${SCENARIO}_$(date +%Y-%m-%d_%H-%M-%S).txt"
cd "$G1_DIR/build"
stdbuf -oL -eL ./g1_coop_nmpc --hardware --scenario "$SCENARIO" 2>&1 | tee -i "$LOG_FILE"
echo "Terminal output saved to $LOG_FILE"
