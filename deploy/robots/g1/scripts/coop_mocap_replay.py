#!/usr/bin/env python3
"""Replay a recorded OptiTrack stream (coop_hw_mocap_record.py) as live Mocap_Est bridge packets.

    deploy/robots/g1/scripts/coop_mocap_replay.py MOCAP_CSV [START_HH:MM:SS] [SECONDS]

Sends each recorded packet to 127.0.0.1:15000 at its recorded time (real time), as if
multi_mocap_bridge were running: the coordinator (or coop_hw_mocap_check.sh) gets real OptiTrack
data, dropouts and glitches included, with no robot and no Motive. Used by
simulate/scripts/coop_sim_real_mocap_shadow.sh to rehearse with real mocap in the simulator.
Do not run it together with the real bridge (same port). Ctrl+C stops.
"""
import socket, struct, sys, time, datetime as dt
import pandas as pd

if len(sys.argv) < 2:
    sys.exit(__doc__)
c = pd.read_csv(sys.argv[1]).sort_values("t_mono")
if len(sys.argv) > 2:
    day = dt.datetime.fromtimestamp(c.t_wall.min()).strftime("%Y-%m-%d")
    t0 = dt.datetime.strptime(day + " " + sys.argv[2], "%Y-%m-%d %H:%M:%S").timestamp()
    c = c[c.t_wall >= t0]
if len(sys.argv) > 3:
    c = c[c.t_wall <= c.t_wall.min() + float(sys.argv[3])]
if c.empty:
    sys.exit("nothing to replay in that window")
fmt = "<III" + "d" * 14
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
dest = ("127.0.0.1", 15000)
start_rec = c.t_mono.iloc[0]
print("replaying %d packets (%.0f s) from %s" % (len(c), c.t_mono.iloc[-1] - start_rec,
      dt.datetime.fromtimestamp(c.t_wall.iloc[0]).strftime("%H:%M:%S")), flush=True)
start = time.monotonic()
try:
    for row in c.itertuples(index=False):
        wait = (row.t_mono - start_rec) - (time.monotonic() - start)
        if wait > 0:
            time.sleep(wait)
        pkt = struct.pack(fmt, 0x4D4F4341, int(row.id), int(row.seq), row.t_mono, row.px, row.py, row.pz,
                          row.qw, row.qx, row.qy, row.qz, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        sock.sendto(pkt, dest)
except KeyboardInterrupt:
    pass
print("replay done", flush=True)
