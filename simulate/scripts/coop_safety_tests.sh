#!/bin/bash
# SIMULATION: the start / stop / fault cases of the cooperative NMPC, each a full sim run (viewer on),
# checked from what the robots actually received and did (coop_safety_check.py). Run it before every
# hardware session and after every change to the coordinator, g1_ctrl's CoopNMPC state or the hands.
#   simulate/scripts/coop_safety_tests.sh            all cases (about 10 minutes)
#   simulate/scripts/coop_safety_tests.sh CASE ...   some of them (names below)
# Each case passes only if: no safety stop, no Passive, no invalid command, the hand commands are
# valid rotations and never jump, the hands stay where they were when CoopNMPC started (also after
# leaving it: the box is attached), and the coordinator reacted as expected.
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
SCRIPTS="$REPO/simulate/scripts"
INPUT="$REPO/simulate/build/sim_test_input"

# name | scenario | coordinator options | during the run | after the run | expected text | hands within [cm]
CASES=(
"refused_shadow|zero_check|--shadow|:|sleep 6|NO START|5"
"refused|zero_check||:|sleep 6|NO START|5"
"shadow_then_RBY|stage2_hold|--shadow|:|\"\$INPUT\" press RB+Y 0.6; sleep 8|SHADOW first command|5"
"run_then_RBY|stage2_hold||:|\"\$INPUT\" press RB+Y 0.6; sleep 8|Solved|5"
"coordinator_killed|stage2_hold||sleep 10; pkill -INT -u \$USER -x g1_coop_nmpc|sleep 8|standing still|5"
"one_robot_leaves|stage2_hold||sleep 10; \"\$INPUT\" press RB+Y 0.6 a|sleep 8|left CoopNMPC|5"
"mocap_faults|mocap_fault||:|sleep 4|NO GOOD MEASUREMENT|15"
"obstacle_misplaced|obstacle_misplaced||:|sleep 6|NO START|5"
)

WANT=("$@")
RESULTS=()
for c in "${CASES[@]}"; do
    IFS='|' read -r NAME SCEN ARGS DURING AFTER EXPECT HOLD <<< "$c"
    if [ ${#WANT[@]} -gt 0 ] && [[ ! " ${WANT[*]} " =~ " $NAME " ]]; then continue; fi
    OUT="/tmp/coop_safety_$(date +%Y-%m-%d_%H-%M-%S)_$NAME"
    mkdir -p "$OUT"
    echo "$DURING" > "$OUT/during.sh"
    echo "$AFTER" > "$OUT/after.sh"
    echo "=== $NAME: scenario $SCEN ${ARGS:+($ARGS)}"
    START=$(date +%s)
    # shellcheck disable=SC2086  (ARGS: zero or one option, split on purpose)
    COOP_TEST_DURING="$OUT/during.sh" COOP_TEST_AFTER="$OUT/after.sh" \
        "$SCRIPTS/coop_nmpc_sim_test.sh" --scenario "$SCEN" --out "$OUT" -- $ARGS > "$OUT/run.txt" 2>&1
    grep -E "Solved|NO START|final payload" "$OUT/run.txt"
    sleep 1
    if [ ! -f "$OUT/coordinator.log" ]; then           # the sim refused to start: say why, and stop here
        grep -vE "^Stopping|Terminated" "$OUT/run.txt" | head -5
        RESULTS+=("NOT RUN  $NAME   (the simulation did not start: see above)")
        break
    fi
    if python3 "$SCRIPTS/coop_safety_check.py" "$OUT" "$START" "$EXPECT" "$HOLD"; then
        RESULTS+=("PASS  $NAME")
    else
        RESULTS+=("FAIL  $NAME   (details above; program output in $OUT)")
    fi
done
echo
echo "=== summary"
printf '%s\n' "${RESULTS[@]}"
# exit status: 0 only if every case ran and passed
for r in "${RESULTS[@]}"; do [[ "$r" == PASS* ]] || exit 1; done
