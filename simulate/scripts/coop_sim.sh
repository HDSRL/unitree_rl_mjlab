#!/bin/bash
# SIMULATION: two G1s carry the box, one full run of a scenario, shown on the screen.
# Everything starts and stops by itself (simulator, sim mocap, both g1_ctrl, coordinator, buttons).
#   simulate/scripts/coop_sim.sh SCENARIO        (deploy/robots/g1/nmpc/scenarios/SCENARIO.yaml)
# Log: deploy/robots/g1/log/coop_nmpc/sim_SCENARIO_<date>.csv
SCENARIO="${1:?Usage: $0 SCENARIO   (a file in deploy/robots/g1/nmpc/scenarios, without .yaml)}"
exec "$(dirname "$0")/coop_nmpc_sim_test.sh" --scenario "$SCENARIO"
