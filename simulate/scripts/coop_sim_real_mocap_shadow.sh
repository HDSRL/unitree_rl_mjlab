#!/bin/bash
# SIMULATION + REAL OPTITRACK, SHADOW: the rehearsal before the coordinator drives real robots.
# The simulated robots run the remote sequence; the coordinator measures with the REAL OptiTrack
# (the calibrated offsets of config/mocap.yaml) and the sim robots' forward kinematics, and only
# holds them (shadow). Checks the real stream, the calibration and the mocap safety on real data.
# Real side: the robots NOT running g1_ctrl (hanging upright in the gantries where the sim puts them,
# see the scenario's sim_start), the box at carry height between them; and the mocap bridge running
# (coop_hw_mocap_bridge.sh). Or, without the real setup, a recorded session:
#   deploy/robots/g1/scripts/coop_mocap_replay.py deploy/robots/g1/log/mocap/mocap_<date>.csv [HH:MM:SS]
#   simulate/scripts/coop_sim_real_mocap_shadow.sh SCENARIO
# Log: deploy/robots/g1/log/coop_nmpc/sim_SCENARIO_realmocap_shadow_<date>.csv
SCENARIO="${1:?Usage: $0 SCENARIO   (a file in deploy/robots/g1/nmpc/scenarios, without .yaml)}"
exec "$(dirname "$0")/coop_nmpc_sim_test.sh" --scenario "$SCENARIO" --real-mocap -- --shadow --real-mocap
