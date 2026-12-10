#!/bin/bash
# SIMULATION, SHADOW: like coop_sim.sh, but once the box is on the palms the robots only hold
# (no walking, hands still). The coordinator measures, solves and logs as in a real run and
# reports the first command ("ok" = frames consistent). The same check as coop_hw_shadow.sh.
#   simulate/scripts/coop_sim_shadow.sh SCENARIO
# Log: deploy/robots/g1/log/coop_nmpc/sim_SCENARIO_shadow_<date>.csv
SCENARIO="${1:?Usage: $0 SCENARIO   (a file in deploy/robots/g1/nmpc/scenarios, without .yaml)}"
exec "$(dirname "$0")/coop_nmpc_sim_test.sh" --scenario "$SCENARIO" -- --shadow
