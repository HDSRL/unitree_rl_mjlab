#!/usr/bin/env python3
"""Start the simulation where the real robots and box are: the start configuration from OptiTrack.

    deploy/robots/g1/scripts/coop_sim_from_mocap.py SCENARIO                      (live: 2 s of the bridge)
    deploy/robots/g1/scripts/coop_sim_from_mocap.py SCENARIO MOCAP_CSV HH:MM:SS   (2 s of a recording)

Place the real robots and the box close to the carrying configuration. This reads OptiTrack once
(robust average over 2 s), applies the calibrated offsets of config/mocap.yaml, and writes
deploy/robots/g1/nmpc/scenarios/SCENARIO_room.yaml: the scenario with sim_robots (each robot's floor
position and heading, from its torso_link) and sim_start (the box: palm-plane position, height,
heading), then generates its MuJoCo scene. The simulation then runs normally from that start:
    simulate/scripts/coop_sim.sh SCENARIO_room          (or coop_sim_shadow.sh)
Live mode listens on 127.0.0.1:15000: the bridge must run, the coordinator must not. No state
estimator is involved: only the start is taken from OptiTrack.
"""
import os, socket, struct, subprocess, sys, time, datetime as dt
import numpy as np, pandas as pd, yaml
from scipy.spatial.transform import Rotation as Rot

G1 = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
REPO = os.path.abspath(os.path.join(G1, "..", "..", ".."))
SCEN = os.path.join(G1, "nmpc", "scenarios")

def read_live(seconds=2.0):
    fmt = "<III" + "d" * 14
    n = struct.calcsize(fmt)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("127.0.0.1", 15000))
    except OSError:
        sys.exit("Port 15000 is in use (coordinator or coop_hw_mocap_check.sh running?)")
    s.settimeout(0.5)
    rows, t0 = [], time.time()
    while time.time() - t0 < seconds:
        try:
            d, _ = s.recvfrom(4096)
        except socket.timeout:
            continue
        if len(d) == n:
            v = struct.unpack(fmt, d)
            if v[0] == 0x4D4F4341:
                rows.append(dict(id=v[1], seq=v[2], px=v[4], py=v[5], pz=v[6], qw=v[7], qx=v[8], qy=v[9], qz=v[10]))
    if not rows:
        sys.exit("No mocap packets: is coop_hw_mocap_bridge.sh running?")
    return pd.DataFrame(rows), "live OptiTrack " + time.strftime("%Y-%m-%d %H:%M:%S")

def read_log(path, hhmmss, seconds=2.0):
    c = pd.read_csv(path)
    day = dt.datetime.fromtimestamp(c.t_wall.min()).strftime("%Y-%m-%d")
    t0 = dt.datetime.strptime(day + " " + hhmmss, "%Y-%m-%d %H:%M:%S").timestamp()
    c = c[(c.t_wall >= t0) & (c.t_wall <= t0 + seconds)]
    if c.empty:
        sys.exit("nothing recorded in that window")
    return c, f"{os.path.basename(path)} at {hhmmss}"

def body_pose(c, i):
    b = c[c.id == i]
    if len(b) < 20:
        sys.exit(f"mocap body {i}: only {len(b)} poses (not tracked?)")
    P = b[["px", "py", "pz"]].to_numpy()
    Q = b[["qx", "qy", "qz", "qw"]].to_numpy()
    Q = Q * np.sign(Q @ Q[0])[:, None]
    R0 = Rot.from_quat(Q.mean(0) / np.linalg.norm(Q.mean(0)))
    keep = (np.degrees((Rot.from_quat(Q) * R0.inv()).magnitude()) < 3.0) & (np.linalg.norm(P - np.median(P, 0), axis=1) < 0.01)
    Qk = Q[keep]
    return np.median(P[keep], 0), Rot.from_quat(Qk.mean(0) / np.linalg.norm(Qk.mean(0)))

def offset(node):
    r = node["rpy_deg"]
    return np.array(node["pos"]), Rot.from_euler("ZYX", [r[2], r[1], r[0]], degrees=True)

def main():
    if len(sys.argv) not in (2, 4):
        sys.exit(__doc__)
    name = sys.argv[1]
    src = os.path.join(SCEN, name + ".yaml")
    if not os.path.isfile(src):
        sys.exit("no scenario " + src)
    c, origin = read_live() if len(sys.argv) == 2 else read_log(sys.argv[2], sys.argv[3])
    cfg = yaml.safe_load(open(os.path.join(G1, "config", "mocap.yaml")))
    ids = cfg["bodies"]
    robots = []
    for r, key in ((0, "robot_a"), (1, "robot_b")):
        p, R = body_pose(c, ids[key])
        to, Ro = offset(cfg["torso_offset_" + "ab"[r]])
        pt, Rt = p + R.apply(to), R * Ro                       # torso_link (pelvis below it)
        robots.append([round(float(pt[0]), 3), round(float(pt[1]), 3), round(float(np.degrees(Rt.as_euler("ZYX")[0])), 1)])
    p, R = body_pose(c, ids["payload"])
    po, Rp = offset(cfg["payload_offset"])
    pp, Rpp = p + R.apply(po), R * Rp
    start = [round(float(pp[0]), 3), round(float(pp[1]), 3), round(float(np.degrees(Rpp.as_euler("ZYX")[0])), 1), round(float(pp[2]), 3)]
    d = np.hypot(robots[0][0] - robots[1][0], robots[0][1] - robots[1][1])
    print(f"from {origin}:\n  robot A ({robots[0][0]:.3f}, {robots[0][1]:.3f}) heading {robots[0][2]:.1f} deg"
          f"\n  robot B ({robots[1][0]:.3f}, {robots[1][1]:.3f}) heading {robots[1][2]:.1f} deg  ({d:.3f} m apart; nominal 1.06)"
          f"\n  box (palm plane) ({start[0]:.3f}, {start[1]:.3f}) height {start[3]:.3f} m, x heading {start[2]:.1f} deg")
    # The scenario, with the start configuration replaced
    text = open(src).read()
    lines = [l for l in text.split("\n") if not l.startswith("sim_start:") and not l.startswith("sim_robots:")]
    i = next(k for k, l in enumerate(lines) if l.startswith("tsim:"))
    head = [f"# GENERATED by coop_sim_from_mocap.py from {origin}: {name}.yaml started where the real",
            "# robots and box were (sim only; the hardware ignores sim_*). Regenerate, do not edit.",
            f"sim_start: [{start[0]}, {start[1]}, {start[2]}, {start[3]}]",
            f"sim_robots: [[{robots[0][0]}, {robots[0][1]}, {robots[0][2]}], [{robots[1][0]}, {robots[1][1]}, {robots[1][2]}]]"]
    out = os.path.join(SCEN, name + "_room.yaml")
    open(out, "w").write("\n".join(head + lines[:i] + lines[i:]))
    subprocess.run([sys.executable, os.path.join(REPO, "simulate", "scripts", "make_coop_scene.py"), out], check=True,
                   stdout=subprocess.DEVNULL)
    print(f"wrote {os.path.relpath(out, REPO)} and its scene. Run:  simulate/scripts/coop_sim.sh {name}_room")

main()
