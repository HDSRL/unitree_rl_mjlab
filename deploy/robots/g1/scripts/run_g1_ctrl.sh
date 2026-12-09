#!/bin/bash
# Run g1_ctrl for one robot inside its network namespace (g1a / g1b).
# Usage: run_g1_ctrl.sh a|b [network]     network defaults to lo (sim).
# Hardware, after two_g1_hw_netns.sh up:   run_g1_ctrl.sh a eth_g1a   /   run_g1_ctrl.sh b eth_g1b
# Run it as yourself, NOT with sudo: it asks for sudo itself and then runs g1_ctrl as you.
# The terminal output is also saved to deploy/robots/g1/log/terminal/ (the [multi] stop messages
# and FixStand events are not in the CSV logs).
ROBOT="$1"
NETWORK="${2:-lo}"                              # ${2:-lo} = 2nd argument, or "lo" if not given
if [ "$ROBOT" != "a" ] && [ "$ROBOT" != "b" ]; then
    echo "Usage: $0 a|b [network]"
    exit 1
fi
if [ "$(id -u)" -eq 0 ]; then
    echo "Run without sudo: the script asks for sudo itself and runs g1_ctrl as you."
    echo "(Under sudo, g1_ctrl would run as root and could not share memory with the other one.)"
    exit 1
fi
# The adapter must be inside this robot's namespace (two_g1_hw_netns.sh renames it eth_g1a/b).
if ! sudo ip -n "g1$ROBOT" link show "$NETWORK" > /dev/null 2>&1; then
    echo "No network '$NETWORK' in namespace g1$ROBOT. Hardware: use eth_g1$ROBOT (after"
    echo "two_g1_hw_netns.sh up). Sim: use lo (after the simulator script set up the namespaces)."
    exit 1
fi
G1_DIR="$(cd "$(dirname "$0")/.." && pwd)"     # deploy/robots/g1
LOG_DIR="$G1_DIR/log/terminal"
mkdir -p "$LOG_DIR"
LOG_FILE="$LOG_DIR/g1_ctrl_${ROBOT}_$(date +%Y-%m-%d_%H-%M-%S).txt"
cd "$G1_DIR/build"
# Enter the namespace as root, then drop back to yourself (logs and shared memory stay yours).
# stdbuf -oL: print each line at once (output into a pipe is otherwise held back in a buffer).
# tee -i: copy the output to the file, and ignore Ctrl+C so g1_ctrl's last lines are saved too.
sudo ip netns exec "g1$ROBOT" sudo -u "$USER" stdbuf -oL -eL ./g1_ctrl --network "$NETWORK" --robot "$ROBOT" 2>&1 \
    | tee -i "$LOG_FILE"
echo "Terminal output saved to $LOG_FILE"
