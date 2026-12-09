#!/bin/bash
# HARDWARE: one network namespace per G1 (g1a, g1b), each holding the adapter cabled to that robot.
# Why: both G1s have the same IP (192.168.123.161) and the same DDS topics (rt/lowcmd, ...).
# Inside its own namespace each g1_ctrl only sees its own robot.
#
# Usage (adapter names change from day to day, so give them every time):
#   sudo ./two_g1_hw_netns.sh up <adapter_for_robot_a> <adapter_for_robot_b>
#   sudo ./two_g1_hw_netns.sh status
#   sudo ./two_g1_hw_netns.sh down            (stop both g1_ctrl first)
# Find the names with:  ip -br link   (USB adapters are usually enx<MAC>). To tell them apart,
# plug in one robot cable at a time and see which adapter goes UP.
#
# Inside its namespace each adapter is renamed to a fixed name, so the rest never changes:
#   deploy/robots/g1/scripts/run_g1_ctrl.sh a eth_g1a
#   deploy/robots/g1/scripts/run_g1_ctrl.sh b eth_g1b
# "down" gives the adapters back to the normal network with their original names.
set -e   # stop at the first command that fails

PC_ADDR=192.168.123.101/24   # this PC on each robot network (the same in both: the namespaces are separate)
ROBOT_IP=192.168.123.161     # G1 motion control board, only for the reachability check
STATE_DIR=/run/two_g1_hw     # remembers each adapter's original name for "down" (/run is cleared at reboot)

if [ "$(id -u)" -ne 0 ]; then
    echo "Run with sudo."
    exit 1
fi

# $1 = namespace, $2 = adapter name in the normal network
move_in() {
    local ns="$1" dev="$2" inside="eth_$1"
    if ip netns list | grep -qw "$ns" && ip -n "$ns" link show "$inside" > /dev/null 2>&1; then
        echo "$ns already holds an adapter ($inside). To change adapters: sudo $0 down, then up again."
        exit 1
    fi
    if ! ip link show "$dev" > /dev/null 2>&1; then
        echo "No adapter '$dev' in the normal network. Names now:"; ip -br link
        exit 1
    fi
    # The adapter with the default route is the lab network (internet, mocap): moving it cuts that.
    if ip route show default | grep -q "dev $dev " && [ "$FORCE" != "1" ]; then
        echo "'$dev' carries the default route (lab network / mocap). Moving it cuts that network."
        echo "If you really want this:  sudo FORCE=1 $0 up ..."
        exit 1
    fi
    ip netns add "$ns" 2>/dev/null || true             # "|| true": fine if it already exists
    mkdir -p "$STATE_DIR"
    echo "$dev" > "$STATE_DIR/$ns"
    ip link set "$dev" netns "$ns"                      # the adapter disappears from the normal network
    ip -n "$ns" link set "$dev" name "$inside"          # fixed name inside the namespace
    ip -n "$ns" addr flush dev "$inside"
    ip -n "$ns" addr add "$PC_ADDR" dev "$inside"
    ip -n "$ns" link set "$inside" up
    ip -n "$ns" link set "$inside" multicast on         # DDS finds the robot by multicast
    ip -n "$ns" link set lo up
    ip -n "$ns" link set lo multicast on
    if ip netns exec "$ns" ping -c 1 -W 1 "$ROBOT_IP" > /dev/null 2>&1; then
        echo "$ns: $dev -> $inside, $PC_ADDR, robot $ROBOT_IP reachable"
    else
        echo "$ns: $dev -> $inside, $PC_ADDR, robot $ROBOT_IP NOT reachable (cable? robot on?)"
    fi
}

# $1 = namespace: adapter back to the normal network under its original name, namespace removed.
move_out() {
    local ns="$1" inside="eth_$1"
    ip netns list | grep -qw "$ns" || return 0
    if [ -n "$(ip netns pids "$ns")" ]; then
        echo "Programs still run in $ns (g1_ctrl?): stop them first. PIDs: $(ip netns pids "$ns" | tr '\n' ' ')"
        exit 1
    fi
    if ip -n "$ns" link show "$inside" > /dev/null 2>&1; then
        local orig
        orig=$(cat "$STATE_DIR/$ns" 2>/dev/null || echo "$inside")
        ip -n "$ns" addr flush dev "$inside"
        ip -n "$ns" link set "$inside" down
        ip -n "$ns" link set "$inside" name "$orig"
        echo "$ns: $inside -> $orig, back in the normal network"
    fi
    # Removing a namespace returns its physical adapters to the normal network.
    ip netns delete "$ns"
    rm -f "$STATE_DIR/$ns"
}

case "$1" in
    up)
        if [ $# -ne 3 ] || [ "$2" == "$3" ]; then
            echo "Usage: sudo $0 up <adapter_for_robot_a> <adapter_for_robot_b>   (two different adapters)"
            exit 1
        fi
        move_in g1a "$2"
        move_in g1b "$3"
        echo "Next: deploy/robots/g1/scripts/run_g1_ctrl.sh a eth_g1a   and   ... b eth_g1b"
        ;;
    down)
        move_out g1a
        move_out g1b
        ;;
    status)
        for ns in g1a g1b; do
            echo "== $ns"
            ip netns list | grep -qw "$ns" && ip -n "$ns" -br addr || echo "   (no namespace)"
        done
        ;;
    *)
        echo "Usage: sudo $0 up <adapter_a> <adapter_b> | down | status"
        exit 1
        ;;
esac
