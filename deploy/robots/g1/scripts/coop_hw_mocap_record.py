#!/usr/bin/env python3
"""Record the OptiTrack stream (Mocap_Est bridge packets) to a CSV, for calibration and analysis.

    deploy/robots/g1/scripts/coop_hw_mocap_record.py [max_seconds]      (default 3600; Ctrl+C stops)

Writes deploy/robots/g1/log/mocap/mocap_<date>.csv: one row per packet, with its arrival time on this
PC (t_mono: monotonic clock, t_wall: wall clock, to line up with the g1_ctrl logs), body id, seq and
pose. Listens on 127.0.0.1:15000 like the coordinator: run it when neither the coordinator nor
coop_hw_mocap_check.sh is running. It only listens: it does not affect the robots.
Then: coop_hw_mocap_quality.py (stream quality), coop_hw_mocap_calibrate.py (offsets).
"""
import os, signal, socket, struct, sys, time

out_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "log", "mocap"))
max_s = float(sys.argv[1]) if len(sys.argv) > 1 else 3600.0
os.makedirs(out_dir, exist_ok=True)
path = os.path.join(out_dir, time.strftime("mocap_%Y-%m-%d_%H-%M-%S.csv"))
fmt = "<III" + "d" * 14                     # MultiBroadcast_node.cpp packet (124 bytes)
size = struct.calcsize(fmt)
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    sock.bind(("127.0.0.1", 15000))
except OSError:
    sys.exit("Port 15000 is in use (coordinator or coop_hw_mocap_check.sh running?)")
sock.settimeout(0.5)
stop = False
def on_signal(*_):
    global stop
    stop = True
signal.signal(signal.SIGINT, on_signal)
signal.signal(signal.SIGTERM, on_signal)
f = open(path, "w")
f.write("t_mono,t_wall,id,seq,px,py,pz,qw,qx,qy,qz\n")
print("recording to", path, "(Ctrl+C to stop)", flush=True)
t0 = time.time()
last_flush = t0
while not stop and time.time() - t0 < max_s:
    try:
        data, _ = sock.recvfrom(4096)
    except socket.timeout:
        continue
    if len(data) != size:
        continue
    v = struct.unpack(fmt, data)
    if v[0] != 0x4D4F4341:
        continue
    f.write("%.6f,%.6f,%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n" % ((time.monotonic(), time.time(), v[1], v[2]) + v[4:11]))
    if time.time() - last_flush > 1.0:
        f.flush()
        last_flush = time.time()
f.close()
print("saved", path)
