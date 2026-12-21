#!/usr/bin/env python3
"""Live view of where the robots and the box are, as the coordinator sees them: a top view of the room.

    deploy/robots/g1/scripts/coop_hw_live_view.py [--scenario NAME] [--obstacle-radius R]
                                                          (close the window or Ctrl+C to stop)

For each robot (Motive rigid bodies G1_A, G1_B):
  torso  torso_link = rigid body pose o torso_offset (config/mocap.yaml)                  cross
  base   pelvis = torso_link o (torso_link in pelvis)^-1                         circle + heading arrow
         The waist joint angle comes from the robot (g1_ctrl); this viewer does not read it and
         takes it as 0 (standing: within about 1-3 deg), so its base heading can differ by that.
And the NMPC payload frame (Payload rigid body o payload_offset), if the box is tracked: a box
outline with its x (robot A -> robot B) arrow.
Obstacles (Motive rigid bodies Obstacle_1, _2, ...): red circles of radius R (default 0.125 m); a body
that is not tracked stays drawn at its last position, hollow and marked LOST. With --scenario NAME
(nmpc/scenarios/NAME.yaml) the viewer also draws, dashed, where that scenario expects each obstacle
relative to the box as it is now (the coordinator places the scenario at the box when the run starts,
and refuses to start if a measured obstacle is farther than obstacles_mocap max_offset_m from that):
place the cylinders so the circles match.
Bars (scenario key bars, horizontal cylinders hung from above, --scenario needed): the bar's Motive body
(Obstacle_k, made with the cylinder upright, markers on one end) gives its axis (body z) and its marker end;
the viewer computes the bar and the spheres the NMPC makes of it exactly like the coordinator (CoopScenario.hpp):
blue bar, dashed blue circles = the NMPC's spheres, and dashed grey = where the scenario expects the bar.
Right panel: side view (room x across, height up) of the box, the bars with their spheres, the posts and the
robots' torsos: what the barriers see in height.
Text panel + terminal (once a second): positions, heading, tilt, base-to-base distance, and whether
each body is tracked. Values outside the coordinator's safety ranges (mocap.yaml) are flagged.

It listens to Motive's NatNet multicast (same poses as the VRPN bridge, which the coordinator
uses), so it runs alongside the bridge and the coordinator without taking their port. It only
listens and asks Motive once for its body names: nothing is sent to the robots.
"""
import os, socket, struct, sys, threading, time
import numpy as np, yaml
from scipy.spatial.transform import Rotation as Rot

G1 = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
MOTIVE, CMD_PORT, DATA_PORT, GROUP = "128.173.27.71", 1510, 1511, "239.255.42.99"
TORSO_IN_PELVIS = np.array([-0.004, 0.0, 0.044])   # g1_27dof.xml, waist joint at 0
BOX = (0.59, 0.385, 0.165)                         # the lab's box [m]
STALE_S = 0.1                                      # a body not tracked for this long is shown as LOST

# ---------- NatNet (3.x): body names once, then frames in a background thread ----------
def ask_motive(mid, payload=b""):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(2.0)
    s.sendto(struct.pack("<HH", mid, len(payload)) + payload, (MOTIVE, CMD_PORT))
    try:
        d, _ = s.recvfrom(65535)
    except socket.timeout:
        sys.exit(f"No NatNet answer from {MOTIVE}: is Motive running and streaming?")
    return struct.unpack_from("<H", d)[0], d[4:]

class Reader:
    def __init__(self, d):
        self.d, self.o = d, 0
    def get(self, fmt):
        v = struct.unpack_from("<" + fmt, self.d, self.o)
        self.o += struct.calcsize("<" + fmt)
        return v
    def int(self):
        return self.get("i")[0]
    def text(self):
        e = self.d.index(b"\0", self.o)
        v = self.d[self.o:e].decode(errors="replace")
        self.o = e + 1
        return v

def body_names():
    mid, d = ask_motive(4)                         # NAT_REQUEST_MODELDEF -> NAT_MODELDEF (5)
    r, names = Reader(d), {}
    for _ in range(r.int()):
        kind = r.int()
        if kind == 0:                              # marker set
            r.text()
            for _ in range(r.int()):
                r.text()
        elif kind == 1:                            # rigid body
            name = r.text()
            bid, _ = r.get("ii")
            r.get("3f")
            n = r.int()
            r.o += 16 * n                          # marker positions (12 n) + required labels (4 n)
            names[bid] = name
        else:
            break
    return names

def bodies_in_frame(d):
    """NAT_FRAMEOFDATA, NatNet 3.x -> [(id, position, quaternion xyzw, tracked)]."""
    r = Reader(d)
    r.int()                                        # frame number
    for _ in range(r.int()):                       # marker sets
        r.text()
        n = r.int()                                # read the count first, then skip (see coop_hw_calibrate.py)
        r.o += 12 * n
    n = r.int()                                    # "other" markers
    r.o += 12 * n
    out = []
    for _ in range(r.int()):
        bid, x, y, z, qx, qy, qz, qw, err, prm = r.get("i3f4ffh")
        out.append((bid, np.array([x, y, z]), np.array([qx, qy, qz, qw]), bool(prm & 1)))
    return out

latest = {}                                        # name -> (time, position, Rotation)
lock = threading.Lock()

def listen(names):
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.connect((MOTIVE, CMD_PORT))
    iface = probe.getsockname()[0]
    probe.close()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("", DATA_PORT))
    s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, socket.inet_aton(GROUP) + socket.inet_aton(iface))
    s.settimeout(0.5)
    while True:
        try:
            data, _ = s.recvfrom(65535)
        except socket.timeout:
            continue
        mid, size = struct.unpack_from("<HH", data)
        if mid != 7:
            continue
        try:
            frame = bodies_in_frame(data[4:4 + size])
        except (struct.error, ValueError):
            continue
        now = time.time()
        with lock:
            for bid, p, q, tracked in frame:
                if tracked and bid in names:
                    latest[names[bid]] = (now, p, Rot.from_quat(q))

# ---------- what the coordinator would compute ----------
def offset(o):
    return np.asarray(o["pos"], float), Rot.from_euler("ZYX", o["rpy_deg"][::-1], degrees=True)

def heading(R):
    x = R.apply([1.0, 0.0, 0.0])
    return np.degrees(np.arctan2(x[1], x[0]))

def tilt(R):
    return np.degrees(np.arccos(np.clip(R.as_matrix()[2, 2], -1, 1)))

def compute(cfg, scen=None):
    now = time.time()
    with lock:
        snap = dict(latest)
    out = {}
    for name, key in (("G1_A", "torso_offset_a"), ("G1_B", "torso_offset_b")):
        if name not in snap or now - snap[name][0] > STALE_S:
            out[name] = None
            continue
        _, pB, RB = snap[name]
        t, R = offset(cfg[key])
        Rt = RB * R                                # torso_link in the world
        pt = pB + RB.apply(t)
        pp = pt - Rt.apply(TORSO_IN_PELVIS)        # pelvis (waist at 0: same rotation as the torso)
        out[name] = {"torso": pt, "base": pp, "R": Rt}
    if "Payload" in snap and now - snap["Payload"][0] <= STALE_S:
        _, pB, RB = snap["Payload"]
        t, R = offset(cfg["payload_offset"])
        out["Payload"] = {"p": pB + RB.apply(t), "R": RB * R}
    else:
        out["Payload"] = None
    out["obstacles"] = {}
    out["bars"] = {}
    bars = {f"Obstacle_{b['mocap']}": b for b in (scen or {}).get("bars", []) or [] if b.get("mocap")}
    moff = cfg.get("obstacle_marker_above_top_m", 0.0)
    for name in sorted(n for n in snap if n.startswith(("Obstacle_", "Human_"))):   # str.startswith takes a tuple
        tseen, pB, RB = snap[name]
        if name in bars:   # like the coordinator: axis = body z, centre = marker end - axis (L/2 + marker offset)
            b = bars[name]
            a = RB.apply([0.0, 0.0, 1.0])
            out["bars"][name] = bar_geometry(pB - a * (b["length"] / 2 + moff), a, b) | {"lost": now - tseen > STALE_S}
        else:
            out["obstacles"][name] = {"p": pB, "lost": now - tseen > STALE_S, "top": pB[2] - moff}
    out["expected"] = {}
    out["bars_expected"] = {}
    if scen is not None and out["Payload"] is not None:        # the scenario placed at the box as it is now
        c, s = np.cos(np.radians(heading(out["Payload"]["R"]))), np.sin(np.radians(heading(out["Payload"]["R"])))
        b = out["Payload"]["p"]
        posts = (scen.get("obstacles_mocap") or {}).get("posts") or []   # Obstacle_k of each post, as the coordinator
        for k, o in enumerate(scen.get("obstacles", []) or []):
            name = f"Obstacle_{posts[k] if k < len(posts) else k + 1}"
            out["expected"][name] = np.array([b[0] + c * o[0] - s * o[1], b[1] + s * o[0] + c * o[1]])
        out["bars_expected"] = {}
        yaw0 = np.radians(heading(out["Payload"]["R"]))
        for bar in scen.get("bars", []) or []:
            x, y, z, yaw = bar["pose"][:4]
            pit = np.radians(bar["pose"][4]) if len(bar["pose"]) > 4 else 0.0   # slanted bar: + = marker end up
            cen = np.array([b[0] + c * x - s * y, b[1] + s * x + c * y, z])
            a = np.array([np.cos(pit) * np.cos(np.radians(yaw) + yaw0), np.cos(pit) * np.sin(np.radians(yaw) + yaw0), np.sin(pit)])
            out["bars_expected"][f"Obstacle_{bar.get('mocap')}"] = bar_geometry(cen, a, bar)
    return out

def bar_geometry(c, a, bar):
    """The bar and the NMPC's spheres (CoopScenario::rebuildBarSpheres): `spheres` pieces of the bar, a sphere
    at the middle of each, radius sqrt(r^2 + (piece / 2)^2)."""
    a = np.asarray(a, float) / np.linalg.norm(a)
    L, r, n = bar["length"], bar["radius"], bar.get("spheres", 6)
    sp = L / n
    centres = [c + a * (-L / 2 + sp * (j + 0.5)) for j in range(n)]
    return {"c": np.asarray(c, float), "a": a, "L": L, "r": r, "spheres": centres, "rs": np.sqrt(r * r + 0.25 * sp * sp)}

def report(out, cfg):
    sf = cfg["safety"]
    lines = []
    for name in ("G1_A", "G1_B"):
        r = out[name]
        if r is None:
            lines.append(f"{name}: LOST (not tracked)")
            continue
        b, t = r["base"], r["torso"]
        flag = "" if sf["pelvis_z"][0] <= b[2] <= sf["pelvis_z"][1] else f"  <- base height outside {sf['pelvis_z']}"
        flag += "" if tilt(r["R"]) <= sf["max_tilt_deg"] else f"  <- tilt > {sf['max_tilt_deg']}"
        lines.append(f"{name}: base ({b[0]:+.3f}, {b[1]:+.3f}, {b[2]:.3f}) m  heading {heading(r['R']):+6.1f}  tilt {tilt(r['R']):4.1f} deg"
                     f" | torso ({t[0]:+.3f}, {t[1]:+.3f}, {t[2]:.3f}){flag}")
    if out["G1_A"] and out["G1_B"]:
        d = np.linalg.norm((out["G1_A"]["base"] - out["G1_B"]["base"])[:2])
        ok = sf["robot_distance"][0] <= d <= sf["robot_distance"][1]
        lines.append(f"base to base {d:.3f} m {'(ok)' if ok else '<- outside ' + str(sf['robot_distance'])}")
    p = out["Payload"]
    if p is None:
        lines.append("Payload: LOST (not tracked)")
    else:
        lines.append(f"Payload frame ({p['p'][0]:+.3f}, {p['p'][1]:+.3f}, {p['p'][2]:.3f}) m  x (A->B) heading {heading(p['R']):+6.1f}"
                     f"  tilt {tilt(p['R']):4.1f} deg")
    for name, o in out["obstacles"].items():
        q = o["p"]
        txt = f"{name}: ({q[0]:+.3f}, {q[1]:+.3f}, {q[2]:.3f}) m" + ("  LOST (last position)" if o["lost"] else "")
        if name in out["expected"]:
            d = np.linalg.norm(q[:2] - out["expected"][name])
            txt += f"  {100 * d:4.1f} cm from where the scenario expects it"
        lines.append(txt)
    for name in out["expected"]:
        if name not in out["obstacles"]:
            lines.append(f"{name}: not in Motive / never tracked")
    for name, b in out["bars"].items():
        c, a = b["c"], b["a"]
        tilt_ = np.degrees(np.arcsin(min(1.0, abs(a[2]))))
        txt = (f"bar {name}: centre ({c[0]:+.3f}, {c[1]:+.3f}) axis z {c[2]:.3f} bottom {c[2] - b['r']:.3f}, "
               f"axis {tilt_:.0f} deg from horizontal" + ("  LOST (last pose)" if b["lost"] else ""))
        e = out["bars_expected"].get(name)
        if e is not None:
            txt += f" | {100 * np.linalg.norm((c - e['c'])[:2]):.1f} cm from expected, height {100 * (c[2] - e['c'][2]):+.1f} cm"
        lines.append(txt)
    for name in out["bars_expected"]:
        if name not in out["bars"]:
            lines.append(f"bar {name}: not in Motive / never tracked")
    lines.append("(base heading: waist joint taken as 0)")
    return lines

# ---------- main: plot + terminal ----------
def main():
    import argparse
    ap = argparse.ArgumentParser(description="Live top view of the robots, the box and the obstacles (mocap).")
    ap.add_argument("--scenario", help="nmpc/scenarios/NAME.yaml: also draw where it expects the obstacles")
    ap.add_argument("--obstacle-radius", type=float, default=0.125, help="radius of the drawn obstacles [m]")
    args = ap.parse_args()
    scen = None
    if args.scenario:
        path = args.scenario if args.scenario.endswith(".yaml") else os.path.join(G1, "nmpc", "scenarios", args.scenario + ".yaml")
        scen = yaml.safe_load(open(path))
    cfg = yaml.safe_load(open(os.path.join(G1, "config", "mocap.yaml")))
    names = body_names()
    print("Motive bodies:", ", ".join(f"{v} ({k})" for k, v in sorted(names.items())))
    threading.Thread(target=listen, args=(names,), daemon=True).start()
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(15, 8), gridspec_kw={"width_ratios": [1, 0.9]})
    fig.canvas.manager.set_window_title("coop NMPC: live mocap (top view)")
    colors = {"G1_A": "tab:blue", "G1_B": "tab:orange"}
    last_print = [0.0]

    def draw(_):
        out = compute(cfg, scen)
        ax.clear()
        ax.set_aspect("equal")
        ax.grid(True, alpha=0.3)
        ax.set_xlabel("x [m] (mocap world)")
        ax.set_ylabel("y [m]")
        pts = []
        for name in ("G1_A", "G1_B"):
            r = out[name]
            if r is None:
                continue
            b, t, c = r["base"], r["torso"], colors[name]
            f = r["R"].apply([1.0, 0.0, 0.0])[:2]
            f = 0.25 * f / np.linalg.norm(f)
            ax.add_patch(plt.Circle(b[:2], 0.12, fill=False, color=c, lw=2))
            ax.arrow(b[0], b[1], f[0], f[1], width=0.012, color=c, length_includes_head=True)
            ax.plot(t[0], t[1], "x", color=c, ms=10, mew=2)
            ax.text(b[0] + 0.14, b[1] + 0.14, f"{name}\nbase z {b[2]:.2f}", color=c, fontsize=9)
            pts += [b[:2], t[:2]]
        p = out["Payload"]
        if p is not None:
            R2 = p["R"].as_matrix()[:2, :2]
            corners = np.array([[sx * BOX[0] / 2, sy * BOX[1] / 2] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))])
            w = corners @ R2.T + p["p"][:2]
            ax.plot(w[:, 0], w[:, 1], "g-", lw=2)
            x = R2 @ [0.2, 0.0]
            ax.arrow(p["p"][0], p["p"][1], x[0], x[1], width=0.008, color="g", length_includes_head=True)
            ax.text(p["p"][0], p["p"][1] - 0.3, f"payload z {p['p'][2]:.2f}", color="g", fontsize=9)
            pts += [p["p"][:2]]
        for name, q in out["expected"].items():
            ax.add_patch(plt.Circle(q, args.obstacle_radius, fill=False, color="tab:red", lw=1, ls="--"))
            ax.text(q[0], q[1] - args.obstacle_radius - 0.06, f"{name[9:]} expected", color="tab:red", fontsize=7, ha="center")
            pts += [q]
        for name, b in out["bars_expected"].items():     # where the scenario expects each bar: dashed grey
            e0, e1 = b["c"] - b["a"] * b["L"] / 2, b["c"] + b["a"] * b["L"] / 2
            ax.plot([e0[0], e1[0]], [e0[1], e1[1]], "--", color="grey", lw=1)
            ax.text(b["c"][0], b["c"][1] + 0.2, f"{name[9:]} expected", color="grey", fontsize=7, ha="center")
            pts += [b["c"][:2]]
        for name, b in out["bars"].items():              # the bar (blue band) and the NMPC's spheres (dashed)
            n2 = np.array([-b["a"][1], b["a"][0]])
            n2 = n2 / max(np.linalg.norm(n2), 1e-9) * b["r"]
            e0, e1 = b["c"][:2] - b["a"][:2] * b["L"] / 2, b["c"][:2] + b["a"][:2] * b["L"] / 2
            poly = np.array([e0 + n2, e1 + n2, e1 - n2, e0 - n2, e0 + n2])
            ax.fill(poly[:, 0], poly[:, 1], color="tab:blue", alpha=0.15 if b["lost"] else 0.35)
            for q in b["spheres"]:
                ax.add_patch(plt.Circle(q[:2], b["rs"], fill=False, color="tab:blue", lw=1, ls="--"))
            ax.text(b["c"][0], b["c"][1], f"bar {name[9:]}" + (" LOST" if b["lost"] else ""), color="navy", fontsize=9,
                    ha="center", va="center")
            pts += [e0, e1]
        for name, o in out["obstacles"].items():
            q = o["p"]
            ax.add_patch(plt.Circle(q[:2], args.obstacle_radius, fill=not o["lost"], alpha=0.35 if not o["lost"] else 1.0,
                                    color="tab:red", lw=2))
            ax.text(q[0], q[1], name.replace("Obstacle_", "") + (" LOST" if o["lost"] else ""), color="darkred", fontsize=9, ha="center", va="center")
            pts += [q[:2]]
        center = np.mean(pts, 0) if pts else np.zeros(2)
        half = max(1.2, 0.6 + max([np.max(np.abs(q - center)) for q in pts], default=0))
        ax.set_xlim(center[0] - half, center[0] + half)
        ax.set_ylim(center[1] - half, center[1] + half)
        side_view(ax2, out)
        lines = report(out, cfg)
        ax.set_title("circle + arrow: base (pelvis) and heading   x: torso_link   green: payload frame\n"
                     "red: obstacles (dashed: where the scenario expects them)", fontsize=9)
        ax.text(0.01, 0.01, "\n".join(lines), transform=ax.transAxes, fontsize=8, family="monospace",
                va="bottom", bbox=dict(facecolor="white", alpha=0.8, edgecolor="none"))
        if time.time() - last_print[0] > 1.0:
            print("\n" + time.strftime("%H:%M:%S") + "\n" + "\n".join(lines), flush=True)
            last_print[0] = time.time()

    def side_view(ax2, out):
        """Room x across, height up: the box, bars with the NMPC's spheres, posts, robot torsos."""
        ax2.clear()
        ax2.set_aspect("equal")
        ax2.grid(True, alpha=0.3)
        ax2.set_xlabel("x [m] (mocap world)")
        ax2.set_ylabel("height [m]")
        ax2.set_title("side view (looking along +y): box, bars + NMPC spheres (dashed), posts", fontsize=9)
        xs = []
        p = out["Payload"]
        if p is not None:   # the real box: centre 0.14 above the payload frame (palm plane), its 8 corners
            R = p["R"]
            cen = p["p"] + R.apply([0.0, 0.0, 0.14])
            cor = np.array([cen + R.apply([sx * BOX[0] / 2, sy * BOX[1] / 2, sz * BOX[2] / 2])
                            for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
            x0, x1, z0, z1 = cor[:, 0].min(), cor[:, 0].max(), cor[:, 2].min(), cor[:, 2].max()
            ax2.fill([x0, x1, x1, x0], [z0, z0, z1, z1], color="g", alpha=0.4)
            ax2.text(cen[0], z1 + 0.03, f"box top {z1:.2f}", color="g", fontsize=8, ha="center")
            xs += [x0, x1]
        for name, b in out["bars"].items():
            e0, e1 = b["c"] - b["a"] * b["L"] / 2, b["c"] + b["a"] * b["L"] / 2
            ax2.fill([e0[0], e1[0], e1[0], e0[0]], [e0[2] - b["r"], e1[2] - b["r"], e1[2] + b["r"], e0[2] + b["r"]],
                     color="tab:blue", alpha=0.15 if b["lost"] else 0.35)
            for q in b["spheres"]:
                ax2.add_patch(plt.Circle((q[0], q[2]), b["rs"], fill=False, color="tab:blue", lw=1, ls="--"))
            ax2.text(b["c"][0], b["c"][2] - b["r"] - 0.05, f"bottom {b['c'][2] - b['r']:.2f}", color="navy", fontsize=8, ha="center")
            xs += [e0[0], e1[0]]
        for name, o in out["obstacles"].items():
            q = o["p"]
            ax2.fill([q[0] - 0.125, q[0] + 0.125, q[0] + 0.125, q[0] - 0.125], [0, 0, o["top"], o["top"]],
                     color="tab:red", alpha=0.3)
            xs += [q[0]]
        for name in ("G1_A", "G1_B"):
            r = out[name]
            if r is not None:
                ax2.plot(r["torso"][0], r["torso"][2], "x", color=colors[name], ms=10, mew=2)
                ax2.text(r["torso"][0] + 0.05, r["torso"][2] + 0.05, name, color=colors[name], fontsize=8)
                xs += [r["torso"][0]]
        cx = np.mean(xs) if xs else 0.0
        half = max(1.0, 0.4 + max([abs(v - cx) for v in xs], default=0))
        ax2.set_xlim(cx - half, cx + half)
        ax2.set_ylim(0.0, 1.8)

    anim = FuncAnimation(fig, draw, interval=150, cache_frame_data=False)   # keep a reference: else it stops
    plt.show()

main()
