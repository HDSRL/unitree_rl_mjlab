#!/bin/bash
# Create (up) or remove (down) one Linux network namespace per simulated G1: g1a, g1b.
# Why: every g1_ctrl uses the same DDS topics (rt/lowcmd, rt/lowstate). Each namespace has its own
# private loopback "lo", so the pair (g1_shm_bridge + g1_ctrl) inside it only hears itself.
# Shared memory (/dev/shm) is NOT split by network namespaces, so both bridges still reach the simulator.
# Usage:  sudo ./two_g1_netns.sh up    |    sudo ./two_g1_netns.sh down
set -e   # bash: stop at the first command that fails

NAMESPACES="g1a g1b"

if [ "$1" == "up" ]; then
    for ns in $NAMESPACES; do
        ip netns add $ns 2>/dev/null || echo "$ns already exists"   # "|| ..." = run only if it failed
        ip netns exec $ns ip link set lo up              # a new namespace starts with its loopback DOWN
        ip netns exec $ns ip link set lo multicast on    # DDS finds other programs by multicast
    done
    ip netns list
elif [ "$1" == "down" ]; then
    for ns in $NAMESPACES; do
        ip netns delete $ns 2>/dev/null || true          # "|| true" = ignore "does not exist"
    done
else
    echo "Usage: sudo $0 up|down"
    exit 1
fi
