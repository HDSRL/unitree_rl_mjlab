#!/bin/bash
# Run g1_ctrl for one robot inside its network namespace (g1a / g1b).
# Usage: run_g1_ctrl.sh a|b [network]     network defaults to lo (sim).
# On hardware the namespace holds that robot's network port, e.g.: run_g1_ctrl.sh a enp2s0
ROBOT="$1"
NETWORK="${2:-lo}"                              # ${2:-lo} = 2nd argument, or "lo" if not given
if [ "$ROBOT" != "a" ] && [ "$ROBOT" != "b" ]; then
    echo "Usage: $0 a|b [network]"
    exit 1
fi
DEPLOY_BUILD="$(cd "$(dirname "$0")/../build" && pwd)"   # deploy/robots/g1/build
cd "$DEPLOY_BUILD"
# Enter the namespace as root, then drop back to yourself (logs and shared memory stay yours).
sudo ip netns exec "g1$ROBOT" sudo -u "$USER" ./g1_ctrl --network "$NETWORK" --robot "$ROBOT"

