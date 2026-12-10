# Mocap_Est: OptiTrack -> UDP bridge

`multi_mocap_bridge` (`MultiBroadcast_node.cpp`) reads rigid bodies from Motive over VRPN and sends
one UDP packet per body (magic "MOCA", id, seq, time, position, quaternion, velocities; 124 bytes)
at a fixed rate. Ids are the order of the body names on the command line. When a body is not seen,
it sends its last packet again (same seq): receivers must judge freshness by seq.

Used by the cooperative NMPC (doc/coop_nmpc.md): bodies `G1_a`, `G1_b` (torso markers) and
`payload`, to 127.0.0.1:15000 at 120 Hz:

    deploy/robots/g1/scripts/coop_hw_mocap_bridge.sh [motive_address]   # default 128.173.27.71:3883

Build (needs VRPN, github.com/vrpn/vrpn, built into <workspace>/Libraries/VRPN_ws/install, or
`cmake .. -DVRPN_ROOT=<install>`):

    cd Mocap_Est && mkdir -p build && cd build && cmake .. && make

Test without Motive: VRPN's `vrpn_server` with dummy trackers
(`vrpn_Tracker_NULL G1_a 1 120.0`, ... in a config file, `vrpn_server -f <file>`), then the
bridge with `localhost:3883`, then `deploy/robots/g1/scripts/coop_hw_mocap_check.sh`.
