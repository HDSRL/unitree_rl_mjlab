#!/usr/bin/env python3
"""Mocap offsets of config/mocap.yaml (torso_offset_a, torso_offset_b, payload_offset) from markers on
the floor: no box on the hands, no assumed grasp, nothing typed in.

    deploy/robots/g1/scripts/coop_hw_calibrate.py               record 20 s now, then calibrate
    deploy/robots/g1/scripts/coop_hw_calibrate.py NATNET_CSV    calibrate again from a saved recording

Set up (Motive: Data Streaming pane, "Unlabeled Markers" on; the rigid bodies G1_A, G1_B, Payload),
then let everything stand still while it records. It calibrates whatever it finds:
  robot G1_A / G1_B  standing in Velocity (sticks at zero; its g1_ctrl log must be running), a loose
                     marker on the floor touching the middle of the toe edge and of the heel edge of
                     both feet. Each foot separately: heading and position from its two markers, tilt
                     from the pelvis IMU, leg forward kinematics -> torso_link -> its offset from the
                     rigid body. The two feet are independent measurements: they must agree.
  Payload            the box flat on the floor, a loose marker touching each bottom corner -> box
                     center and long side -> the NMPC payload frame -> its offset from the rigid body.
Keep each object's markers apart from the others' (calibration/floor_markers.yaml: search radii).

It records Motive's NatNet stream itself (individual markers + rigid bodies, saved to
log/mocap/natnet_<date>.csv): NatNet's rigid-body poses equal the VRPN bridge's that the coordinator
uses (checked 2026-12-11: 0.05 mm, 0.02 deg). It only listens and asks Motive for its version and
body names: it changes nothing in Motive, on the robots or in config/mocap.yaml. It prints the
mocap.yaml lines and saves them with all checks in calibration/mocap_<date>/calib_<time>.yaml;
copying them into config/mocap.yaml is your decision.
Written for NatNet 3.x (Motive 2.2 streams 3.1); refuses other versions.
"""
import os, sys, glob, json, socket, struct, time, datetime as dt
import numpy as np, pandas as pd, yaml
from scipy.spatial.transform import Rotation as Rot

G1 = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SETTINGS = os.path.join(G1, "calibration", "floor_markers.yaml")
MOCAP_YAML = os.path.join(G1, "config", "mocap.yaml")
MODEL = os.path.join(G1, "../../../src/assets/robots/unitree_g1/xmls/g1_27dof.xml")
ROBOTS = {"G1_A": "a", "G1_B": "b"}          # Motive rigid body name -> g1_ctrl log suffix / offset key

# ============================================================================================
# 1. Recording: Motive's NatNet stream
# ============================================================================================
MOTIVE = "128.173.27.71"                     # the lab's Motive PC (as coop_hw_mocap_bridge.sh)
CMD_PORT, DATA_PORT, GROUP = 1510, 1511, "239.255.42.99"
UNLABELED = 0x10                             # labeled-marker params bit (NatNet 3): in no asset

def ask_motive(message_id, payload=b""):
    """Send one NatNet command to Motive, return (reply id, reply bytes)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(2.0)
    s.sendto(struct.pack("<HH", message_id, len(payload)) + payload, (MOTIVE, CMD_PORT))
    try:
        data, _ = s.recvfrom(65535)
    except socket.timeout:
        sys.exit(f"No NatNet answer from {MOTIVE}:{CMD_PORT}: is Motive running and streaming?")
    mid, size = struct.unpack_from("<HH", data)
    return mid, data[4:4 + size]

class Reader:
    """Reads little-endian fields one after another from a NatNet packet."""
    def __init__(self, d):
        self.d, self.o = d, 0
    def get(self, fmt):
        v = struct.unpack_from("<" + fmt, self.d, self.o)
        self.o += struct.calcsize("<" + fmt)
        return v
    def int(self):
        return self.get("i")[0]
    def skip(self, nbytes):
        self.o += nbytes
    def text(self):
        e = self.d.index(b"\0", self.o)
        v = self.d[self.o:e].decode(errors="replace")
        self.o = e + 1
        return v

def body_names():
    """NAT_REQUEST_MODELDEF (4) -> NAT_MODELDEF (5): {rigid body id: name}."""
    mid, d = ask_motive(4)
    if mid != 5:
        sys.exit("Motive did not send its model definitions")
    r, names = Reader(d), {}
    for _ in range(r.int()):
        kind = r.int()
        if kind == 0:                            # marker set: name, marker names
            r.text()
            for _ in range(r.int()):
                r.text()
        elif kind == 1:                          # rigid body: name, id, parent, offset, markers
            name = r.text()
            bid, _ = r.get("ii")
            r.get("3f")
            n = r.int()
            r.skip(12 * n + 4 * n)               # marker positions, required labels
            names[bid] = name
        else:
            break                                # skeletons, force plates...: the bodies came first
    return names

def parse_frame(d):
    """NAT_FRAMEOFDATA (7), NatNet 3.x -> frame number, loose markers, rigid bodies, and the Payload
    rigid body's own markers (its marker set: the box's center marker is one of them)."""
    r = Reader(d)
    fn = r.int()
    payload_set = []
    for _ in range(r.int()):                     # marker sets: name, positions
        name = r.text()
        n = r.int()                              # (read a count first, then skip: see the note below)
        if name == "Payload":
            payload_set = [r.get("3f") for _ in range(n)]
        else:
            r.skip(12 * n)
    n = r.int()                                  # "other" markers (here: the assets' own markers)
    r.skip(12 * n)
    bodies = []
    for _ in range(r.int()):
        bid, x, y, z, qx, qy, qz, qw, err, prm = r.get("i3f4ffh")
        bodies.append((bid, x, y, z, qx, qy, qz, qw, prm))
    for _ in range(r.int()):                     # skeletons: id, rigid bodies
        r.int()
        n = r.int()
        r.skip(n * struct.calcsize("<i3f4ffh"))
    loose = []
    for _ in range(r.int()):                     # labeled-marker list: id, xyz, size, params, residual
        mk, x, y, z, size, prm, res = r.get("i3ffhf")
        if prm & UNLABELED:
            loose.append((mk, x, y, z))
    return fn, loose, bodies, payload_set
# Note: never write `o += 12 * read_count()` with a read that advances o itself: Python loads o
# BEFORE the call runs, and the 4 bytes of the count are lost (this bug once cost every frame).

def record(seconds):
    mid, d = ask_motive(0, b"Ping\0".ljust(270, b"\0") + bytes([3, 1, 0, 0]))   # NAT_CONNECT
    if mid != 1 or d[260] != 3:
        sys.exit(f"Motive streams NatNet {tuple(d[260:264])}: this script parses 3.x only")
    names = body_names()
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.connect((MOTIVE, CMD_PORT))
    iface = probe.getsockname()[0]               # this PC's address toward Motive
    probe.close()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("", DATA_PORT))
    s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, socket.inet_aton(GROUP) + socket.inet_aton(iface))
    s.settimeout(0.5)
    os.makedirs(os.path.join(G1, "log", "mocap"), exist_ok=True)
    path = os.path.join(G1, "log", "mocap", time.strftime("natnet_%Y-%m-%d_%H-%M-%S.csv"))
    print(f"Motive bodies: {', '.join(f'{v} ({k})' for k, v in sorted(names.items()))}")
    print(f"recording {seconds:.0f} s: keep everything still...", flush=True)
    rows, t0 = [], time.time()
    while time.time() - t0 < seconds:
        try:
            data, _ = s.recvfrom(65535)
        except socket.timeout:
            continue
        mid, size = struct.unpack_from("<HH", data)
        if mid != 7:
            continue
        try:
            fn, loose, bodies, payload_set = parse_frame(data[4:4 + size])
        except (struct.error, ValueError):
            continue                             # a malformed packet: skip it
        now = time.time()
        rows += [(now, fn, "m", i, "", x, y, z, np.nan, np.nan, np.nan, np.nan, 0) for i, x, y, z in loose]
        rows += [(now, fn, "b", i, names.get(i, ""), x, y, z, qx, qy, qz, qw, p) for i, x, y, z, qx, qy, qz, qw, p in bodies]
        rows += [(now, fn, "s", k, "Payload", x, y, z, np.nan, np.nan, np.nan, np.nan, 0) for k, (x, y, z) in enumerate(payload_set)]
    if not rows:
        sys.exit("no NatNet frames arrived: Motive streaming on? this PC on the lab network?")
    pd.DataFrame(rows, columns="t_wall,frame,kind,id,name,x,y,z,qx,qy,qz,qw,params".split(",")).to_csv(path, index=False)
    print(f"saved {path}")
    return path

# ============================================================================================
# 2. What the recording shows: still rigid bodies and still loose markers
# ============================================================================================
class Skip(Exception):
    """This object cannot be calibrated from this recording (the reason is the message)."""

def mean_rot(Q):
    """Average of close rotations given as quaternions (x, y, z, w)."""
    Q = Q * np.sign(Q @ Q[0])[:, None]           # q and -q are the same rotation: same sign first
    q = Q.mean(0)
    return Rot.from_quat(q / np.linalg.norm(q))

def body_pose(rec, name, t0, t1):
    """Median position and mean rotation of a rigid body that must stand still in [t0, t1]."""
    b = rec[(rec.kind == "b") & (rec.name == name) & (rec.t_wall >= t0) & (rec.t_wall <= t1)]
    b = b[b.params.astype(int) & 1 == 1]         # params bit 0: tracked in that frame
    if len(b) < 240:
        raise Skip(f"{name}: tracked in only {len(b)} frames (need 2 s)")
    P, Q = b[["x", "y", "z"]].to_numpy(), b[["qx", "qy", "qz", "qw"]].to_numpy()
    R = mean_rot(Q)
    keep = (np.linalg.norm(P - np.median(P, 0), axis=1) < 0.01) & \
           (np.degrees((Rot.from_quat(Q) * R.inv()).magnitude()) < 3)    # drop single-frame spikes
    if keep.mean() < 0.8:
        raise Skip(f"{name}: {100 * (1 - keep.mean()):.0f}% of the frames are spikes: fix its markers")
    P, Q = P[keep], Q[keep]
    R = mean_rot(Q)
    mm, deg = 1000 * P.std(0).max(), np.degrees((Rot.from_quat(Q) * R.inv()).magnitude()).std()
    if mm > 3.0 or deg > 1.0:
        raise Skip(f"{name} moved while recording ({mm:.1f} mm, {deg:.2f} deg)")
    return np.median(P, 0), R, f"{keep.sum()} frames, spread {mm:.1f} mm / {deg:.2f} deg"

def loose_markers(rec, t0, t1):
    """One entry per physical loose marker, with its steady position. Motive gives a marker a new
    id when it blinks, so ids at the same place (1 cm) are one marker. A marker that cameras only
    partly see can flip between positions a few mm apart: the frames within 5 mm of its median
    are used (3 mm over a 0.6 m box is 0.3 deg)."""
    m = rec[(rec.kind == "m") & (rec.t_wall >= t0) & (rec.t_wall <= t1)]
    nframes = rec[(rec.t_wall >= t0) & (rec.t_wall <= t1)].frame.nunique()
    groups = []
    for _, g in m.groupby("id"):
        p = g[["x", "y", "z"]].to_numpy()
        for grp in groups:
            if np.linalg.norm(grp["med"] - np.median(p, 0)) < 0.01:
                grp["pts"].append(p)
                break
        else:
            groups.append({"med": np.median(p, 0), "pts": [p]})
    out = []
    for grp in groups:
        p = np.concatenate(grp["pts"])
        near = np.linalg.norm(p - np.median(p, 0), axis=1) < 0.005
        out.append({"p": p[near].mean(0) if near.any() else np.median(p, 0),
                    "seen": len(p) / nframes, "steady": near.mean()})
    return out

def nearby_floor_markers(markers, center, radius, floor_max, name, height=None):
    """The steady floor-level markers within radius (horizontal) of center; prints all close ones.
    height: the calibration markers' center height above the floor (floor_markers.yaml); markers more
    than 1.2 cm from it (e.g. flat stickers lying on the floor) are not used."""
    cand = [m for m in markers if m["p"][2] < floor_max and np.linalg.norm(m["p"][:2] - center[:2]) < radius + 0.5]
    picked = []
    print(f"  floor markers near {name}:")
    for m in sorted(cand, key=lambda m: np.linalg.norm(m["p"][:2] - center[:2])):
        dist = np.linalg.norm(m["p"][:2] - center[:2])
        right_height = height is None or abs(m["p"][2] - height) < 0.012
        ok = dist < radius and m["seen"] > 0.8 and m["steady"] > 0.6 and right_height
        if ok:
            picked.append(m["p"])
        print(f"    {np.round(m['p'], 3)}  {100 * dist:.0f} cm away, seen {100 * m['seen']:.0f}%, "
              f"{100 * m['steady']:.0f}% at its position{'' if right_height else ', not at the marker height'}"
              f"{'  <- used' if ok else ''}")
    if len(picked) != 4:
        raise Skip(f"{name}: {len(picked)} markers qualify (need 4 within {100 * radius:.0f} cm, "
                   f"seen > 80%, > 60% of it within 5 mm of one position)")
    return picked

def current_offset(key):
    o = yaml.safe_load(open(MOCAP_YAML))[key]
    return np.asarray(o["pos"], float), Rot.from_euler("ZYX", o["rpy_deg"][::-1], degrees=True)

def offset(R_body, p_body, R_frame, p_frame):
    """frame = body o offset  ->  offset = body^-1 o frame (as the coordinator applies it)."""
    return R_body.inv().apply(p_frame - p_body), R_body.inv() * Rot.from_matrix(R_frame)

def yaml_line(key, t, R):
    rpy = R.as_euler("ZYX", degrees=True)[::-1]  # mocap.yaml order: roll, pitch, yaw
    return f"{key}: {{pos: [{t[0]:.4f}, {t[1]:.4f}, {t[2]:.4f}], rpy_deg: [{rpy[0]:.2f}, {rpy[1]:.2f}, {rpy[2]:.2f}]}}"

def versus_current(key, t, R):
    p0, R0 = current_offset(key)
    return 100 * np.linalg.norm(t - p0), np.degrees((R0.inv() * R).magnitude())

# ============================================================================================
# 3. Robots: torso_offset_a / torso_offset_b from the feet
# ============================================================================================
JOINTS = ["left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
          "left_ankle_pitch_joint", "left_ankle_roll_joint", "right_hip_pitch_joint", "right_hip_roll_joint",
          "right_hip_yaw_joint", "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
          "waist_yaw_joint", "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
          "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
          "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
          "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint"]
# The sole in each ankle_roll_link frame, from the foot collision capsules of g1_27dof.xml (ends
# x -0.054 / 0.132, radius 0.01, bottom at z -0.035; center line y = 0). The real foot matched it
# on 2026-12-11 (toe-heel markers 23.2-23.4 cm apart = 20.6 cm + 2 x 13 mm marker offset).
TOE_X, HEEL_X, SOLE_Z = 0.142, -0.064, -0.035

def robot_log(letter, t0, t1):
    """This robot's g1_ctrl log that covers the recording, and its rows there."""
    logs = sorted(glob.glob(os.path.join(G1, "log", "deployment", f"velocity_*_{letter}.csv")))
    for log in reversed(logs):
        start = dt.datetime.strptime(os.path.basename(log)[9:28], "%Y-%m-%d_%H-%M-%S").timestamp()
        if start > t0:
            continue
        cols = ["timestep", "command_vx", "command_vy", "command_yaw_rate"] + \
               [f"joint_pos_{i}" for i in range(27)] + ["imu_quat_w", "imu_quat_x", "imu_quat_y", "imu_quat_z"]
        d = pd.read_csv(log, usecols=cols, on_bad_lines="skip").dropna()
        d["t_wall"] = start + d.timestep
        d = d[(d.t_wall >= t0) & (d.t_wall <= t1)]
        if len(d) < 250:
            raise Skip(f"robot {letter.upper()}: its newest log ({os.path.basename(log)}) does not cover the "
                       f"recording: robot in Velocity, g1_ctrl running?")
        return log, d
    raise Skip(f"robot {letter.upper()}: no g1_ctrl log from before the recording")

def still_window(d):
    """The longest stretch of the log rows with the sticks at zero (>= 5 s)."""
    still = (d[["command_vx", "command_vy", "command_yaw_rate"]].abs().max(axis=1) < 0.01).to_numpy()
    t = d.t_wall.to_numpy()
    best, i = None, 0
    while i < len(still):
        if still[i]:
            j = i
            while j + 1 < len(still) and still[j + 1]:
                j += 1
            if best is None or t[j] - t[i] > t[best[1]] - t[best[0]]:
                best = (i, j)
            i = j + 1
        else:
            i += 1
    if best is None or t[best[1]] - t[best[0]] < 5.0:
        raise Skip("the sticks were not at zero for 5 s while recording")
    return t[best[0]], t[best[1]]

def leg_fk(q):
    """For each foot: torso_link pose in the foot's frame (ankle_roll_link), foot rotation in the pelvis."""
    import mujoco
    M = mujoco.MjModel.from_xml_path(MODEL)
    D = mujoco.MjData(M)
    D.qpos[3] = 1.0                              # free-joint quaternion (w, x, y, z) = identity: pelvis at origin
    for i, j in enumerate(JOINTS):               # log order -> MuJoCo qpos slot (the orders differ)
        D.qpos[M.jnt_qposadr[mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_JOINT, j)]] = q[i]
    mujoco.mj_kinematics(M, D)                   # positions only, no dynamics
    def pose(name):
        k = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, name)
        return D.xpos[k].copy(), D.xmat[k].reshape(3, 3).copy()      # xmat: a flat 9-vector
    p_t, R_t = pose("torso_link")
    fk = {}
    for side in ("left", "right"):
        p_f, R_f = pose(f"{side}_ankle_roll_link")
        fk[side] = dict(p_ft=R_f.T @ (p_t - p_f), R_ft=R_f.T @ R_t, R_pf=R_f,    # torso in foot; foot in pelvis
                        mid=p_f + R_f @ np.array([(TOE_X + HEEL_X) / 2, 0.0, SOLE_Z]))   # sole middle, pelvis frame
    return fk

def label_feet(P, fwd, sep, want):
    """4 foot markers -> candidate labellings {left/right: (toe, heel)}.
    Pairs from geometry: each toe-heel pair ~ want long, the two feet ~ sep apart (the robot's own FK);
    not from the offset (after a rigid body is re-created the current offset points anywhere).
    Which end is the toe: along fwd (the torso's x with the current offset) if that clearly agrees
    (within 45 deg): one labelling; else both (the robot facing one way or the other)."""
    pairings = [((0, 1), (2, 3)), ((0, 2), (1, 3)), ((0, 3), (1, 2))]
    dist = lambda a, b: np.linalg.norm((a - b)[:2])
    def misfit(pr):
        (i, j), (k, l) = pr
        return abs(dist(P[i], P[j]) - want) + abs(dist(P[k], P[l]) - want) + abs(dist((P[i] + P[j]) / 2, (P[k] + P[l]) / 2) - sep)
    pairs = min(pairings, key=misfit)
    u = (P[pairs[0][1]] - P[pairs[0][0]])[:2]
    u /= np.linalg.norm(u)
    c = u @ fwd
    dirs = [np.sign(c) * u] if abs(c) >= np.cos(np.radians(45)) else [u, -u]
    out = []
    for t in dirs:                               # t: the robot's facing direction (toe side)
        left_dir = np.array([-t[1], t[0]])
        feet = []
        for i, j in pairs:
            toe, heel = (P[i], P[j]) if (P[i] - P[j])[:2] @ t > 0 else (P[j], P[i])
            feet.append((((toe + heel) / 2)[:2] @ left_dir, toe, heel))
        feet.sort(key=lambda f: f[0])            # smaller "left" coordinate: the right foot
        out.append((t, {"right": feet[0][1:], "left": feet[1][1:]}))
    return out

def room_direction(v):
    """'+x', '-y', ... : the room axis closest to the horizontal direction v."""
    a = np.degrees(np.arctan2(v[1], v[0]))
    return min((("+x", 0), ("+y", 90), ("-x", 180), ("-x", -180), ("-y", -90)), key=lambda c: abs(a - c[1]))[0]

def calibrate_robot(rec, name, t0, t1, markers, cfg):
    letter, key = ROBOTS[name], f"torso_offset_{ROBOTS[name]}"
    edge, height = cfg["marker_offset_mm"]["edge"] / 1000, cfg["marker_offset_mm"]["height"] / 1000
    log, d = robot_log(letter, t0, t1)
    w0, w1 = still_window(d)
    rows = d[(d.t_wall >= w0) & (d.t_wall <= w1)]
    pB, RB, info = body_pose(rec, name, w0, w1)
    print(f"  log {os.path.basename(log)}, standing still {w1 - w0:.0f} s; {name}: {info}")
    q = rows[[f"joint_pos_{n}" for n in range(27)]].median().to_numpy()
    R_imu = mean_rot(rows[["imu_quat_x", "imu_quat_y", "imu_quat_z", "imu_quat_w"]].to_numpy()).as_matrix()
    R_tilt = Rot.from_euler("z", -np.arctan2(R_imu[1, 0], R_imu[0, 0])).as_matrix() @ R_imu   # IMU yaw drifts: drop it
    fk = leg_fk(q)
    want = TOE_X - HEEL_X + 2 * edge
    sep = np.linalg.norm((fk["left"]["mid"] - fk["right"]["mid"])[:2])       # the feet's distance, from the legs
    # facing hint: the torso's x axis with the current offset (only used if it clearly agrees)
    fwd = (RB * current_offset(key)[1]).apply([1.0, 0.0, 0.0])[:2]
    fwd /= np.linalg.norm(fwd)
    cands = label_feet(nearby_floor_markers(markers, pB, cfg["search_radius_m"], 0.10, name, height), fwd, sep, want)
    if len(cands) == 1:
        return solve_robot(cands[0][1], key, log, R_tilt, fk, want, height, RB, pB)
    # The current offset does not tell which way the robot faces (rigid body re-created?): ask.
    print(f"  {name}: its current offset does not say which way it faces (rigid body re-created?).")
    for k, (t, feet) in enumerate(cands):
        print(f"\n  option {k + 1}: {name} faces {room_direction(t)} (heading {np.degrees(np.arctan2(t[1], t[0])):+.0f} deg in the room)")
        solve_robot(feet, key, log, R_tilt, fk, want, height, RB, pB)
    try:
        answer = input(f"\n  Which way does {name} face really: option 1 ({room_direction(cands[0][0])}) or 2 "
                       f"({room_direction(cands[1][0])})? Enter 1, 2 or the direction (nothing: skip): ").strip()
    except EOFError:
        answer = ""
    for k, (t, _) in enumerate(cands):           # the direction itself, e.g. "+y", also works
        if answer == room_direction(t):
            answer = str(k + 1)
    if answer not in ("1", "2"):
        raise Skip("facing not given: not calibrated")
    print(f"  -> option {answer}")
    return solve_robot(cands[int(answer) - 1][1], key, log, R_tilt, fk, want, height, RB, pB)

def solve_robot(feet, key, log, R_tilt, fk, want, height, RB, pB):
    """torso_link from each foot (heading and position from its markers, tilt from the IMU, leg FK),
    then the offset from the rigid body; prints each foot and returns (results, t, R) of the average."""
    res = {"log": os.path.basename(log), "imu_tilt_deg": round(float(np.degrees(np.arccos(np.clip(R_tilt[2, 2], -1, 1)))), 2)}
    torso = {}
    for side in ("left", "right"):
        toe, heel = feet[side]
        L = np.linalg.norm((toe - heel)[:2])
        if abs(L - want) > 0.03:
            raise Skip(f"{side} toe-heel markers {100 * L:.1f} cm apart, expected {100 * want:.1f}: not touching the edges?")
        if abs(toe[2] - heel[2]) > 0.01:
            raise Skip(f"{side} toe and heel markers not at the same height")
        heading = np.arctan2(*(toe - heel)[[1, 0]])
        mid_w = np.r_[((toe + heel) / 2)[:2], (toe[2] + heel[2]) / 2 - height]   # sole middle, on the floor
        # pelvis = IMU tilt, with the yaw that makes this foot (through the leg) point along heading
        x_f = R_tilt @ fk[side]["R_pf"][:, 0]
        R_wp = Rot.from_euler("z", heading - np.arctan2(x_f[1], x_f[0])).as_matrix() @ R_tilt
        R_wf = R_wp @ fk[side]["R_pf"]
        p_wf = mid_w - R_wf @ np.array([(TOE_X + HEEL_X) / 2, 0.0, SOLE_Z])
        torso[side] = (p_wf + R_wf @ fk[side]["p_ft"], R_wf @ fk[side]["R_ft"])
        t, R = offset(RB, pB, torso[side][1], torso[side][0])
        sole = np.degrees(np.arccos(np.clip(R_wf[2, 2], -1, 1)))
        res[side] = {"marker_spacing_cm": round(100 * L, 1), "sole_tilt_deg": round(float(sole), 2), "offset": yaml_line(key, t, R)}
        print(f"  {side:5} foot: toe-heel {100 * L:.1f} cm (expected {100 * want:.1f}), sole tilt {sole:.2f} deg"
              f"{' (> 2: not flat, or a joint/marker off)' if sole > 2 else ''}\n         {yaml_line(key, t, R)}")
    (pl, Rl), (pr, Rr) = torso["left"], torso["right"]
    dp, da = 100 * np.linalg.norm(pl - pr), np.degrees(Rot.from_matrix(Rl.T @ Rr).magnitude())
    t, R = offset(RB, pB, mean_rot(Rot.from_matrix(np.stack([Rl, Rr])).as_quat()).as_matrix(), (pl + pr) / 2)
    res.update(feet_apart_cm=round(dp, 2), feet_apart_deg=round(da, 2), usable=bool(dp <= 2 and da <= 2), offset=yaml_line(key, t, R))
    print(f"  left vs right foot: {dp:.1f} cm, {da:.2f} deg -> "
          f"{'AGREE: usable' if res['usable'] else 'DISAGREE (> 2 cm or 2 deg): not usable, re-place the markers'}")
    return res, t, R

# ============================================================================================
# 4. Payload: payload_offset from the box's corners
# ============================================================================================
BOX = (0.59, 0.385, 0.165)    # the lab's box [m]: length (x: robot A's end -> robot B's end), width, height
CARRY_BOX_DZ = 0.14           # NMPC payload frame: the palm plane, this far below the box center

def calibrate_payload(rec, t0, t1, markers, cfg):
    edge, height = cfg["marker_offset_mm"]["edge"] / 1000, cfg["marker_offset_mm"]["height"] / 1000
    pB, RB, info = body_pose(rec, "Payload", t0, t1)
    print(f"  Payload: {info}")
    C = nearby_floor_markers(markers, pB, cfg["payload_search_radius_m"], 0.10, "Payload", height)
    # long sides: of the 3 ways to split 4 corners into 2 pairs, the 2 corners of a short end are
    # closest; the ends' midpoints give the long axis. B's end: along +x of the current offset
    # (the Payload rigid body's own frame decides, so A/B stay as the last calibration had them).
    pairings = [((0, 1), (2, 3)), ((0, 2), (1, 3)), ((0, 3), (1, 2))]
    ends = min(pairings, key=lambda pr: sum(np.linalg.norm((C[i] - C[j])[:2]) for i, j in pr))
    mids = [(C[i] + C[j]) / 2 for i, j in ends]
    x_old = (RB * current_offset("payload_offset")[1]).apply([1.0, 0.0, 0.0])[:2]
    if (mids[1] - mids[0])[:2] @ x_old < 0:
        mids = mids[::-1]
        ends = ends[::-1]
    a_mid, b_mid = mids
    grow = 2 * edge / np.sqrt(2)                 # each marker sits diagonally outside its corner
    length = np.linalg.norm((b_mid - a_mid)[:2])
    width = np.mean([np.linalg.norm((C[i] - C[j])[:2]) for i, j in ends])
    z = np.array([c[2] for c in C])
    (a1, a2), (b1, b2) = [(C[i], C[j]) for i, j in ends]
    d1, d2 = np.linalg.norm((a1 - b1)[:2]), np.linalg.norm((a2 - b2)[:2])
    d3, d4 = np.linalg.norm((a1 - b2)[:2]), np.linalg.norm((a2 - b1)[:2])
    diag_err = abs(d1 - d2) if d1 + d2 > d3 + d4 else abs(d3 - d4)      # the longer pairing: diagonals
    print(f"  box: length {100 * length:.1f} cm (expected {100 * (BOX[0] + grow):.1f}), width {100 * width:.1f} "
          f"(expected {100 * (BOX[1] + grow):.1f}), diagonals differ {100 * diag_err:.1f} cm, corner heights {1000 * np.ptp(z):.0f} mm apart")
    if abs(length - BOX[0] - grow) > 0.03 or abs(width - BOX[1] - grow) > 0.03:
        raise Skip("the corners do not match the box's size")
    if diag_err > 0.02 or np.ptp(z) > 0.01:
        raise Skip("the corners are not a flat rectangle: a marker misplaced?")
    yaw = np.arctan2(*(b_mid - a_mid)[[1, 0]])
    floor = z.mean() - height
    # center (x, y): the box's center marker (the Payload rigid body's marker nearest the corners'
    # center), checked against the corners; height: the floor + half the box
    center_xy, source, dc = ((a_mid + b_mid) / 2)[:2], "corners", None
    s = rec[(rec.kind == "s") & (rec.t_wall >= t0) & (rec.t_wall <= t1)]
    if len(s):
        cm = min((g[["x", "y", "z"]].median().to_numpy() for _, g in s.groupby("id")),
                 key=lambda p: np.linalg.norm(p[:2] - center_xy))
        dc = np.linalg.norm(cm[:2] - center_xy)
        print(f"  center marker at {np.round(cm, 3)}: {100 * dc:.1f} cm from the corners' center, "
              f"{100 * (cm[2] - floor - BOX[2]):.1f} cm above the top face")
        if dc > 0.015:
            raise Skip(f"the center marker is {100 * dc:.1f} cm from the corners' center (> 1.5): not at the center?")
        center_xy, source = cm[:2], "center marker"
    else:
        print("  no Payload marker set in the recording: center from the corners")
    p_frame = np.r_[center_xy, floor + BOX[2] / 2 - CARRY_BOX_DZ]
    print(f"  robot A's end at {np.round(a_mid[:2], 2)}, robot B's end at {np.round(b_mid[:2], 2)}: "
          f"check these match the A / B labels on the box")
    t, R = offset(RB, pB, Rot.from_euler("z", yaw).as_matrix(), p_frame)
    tilt = np.degrees(np.arccos(np.clip(RB.as_matrix()[2, 2], -1, 1)))
    return {"center_from": source, "center_marker_vs_corners_cm": None if dc is None else round(100 * dc, 2),
            "length_cm": round(100 * length, 1), "width_cm": round(100 * width, 1), "diagonals_cm": round(100 * diag_err, 2),
            "rigid_body_tilt_deg": round(float(tilt), 1), "a_end": [round(float(v), 3) for v in a_mid[:2]],
            "b_end": [round(float(v), 3) for v in b_mid[:2]], "usable": True, "offset": yaml_line("payload_offset", t, R)}, t, R

# ============================================================================================
# 5. Main: record (or load), calibrate what is there, report and save
# ============================================================================================
def main():
    cfg = yaml.safe_load(open(SETTINGS))
    if len(sys.argv) == 1:
        path = record(cfg.get("record_seconds", 20))
    elif len(sys.argv) == 2 and sys.argv[1].endswith(".csv"):
        path = sys.argv[1]
    else:
        sys.exit(__doc__)
    rec = pd.read_csv(path)
    t0, t1 = rec.t_wall.min(), rec.t_wall.max()
    markers = loose_markers(rec, t0, t1)
    present = set(rec[rec.kind == "b"].name.dropna())
    results, lines = {}, []
    for name in ("G1_A", "G1_B", "Payload"):
        print(f"\n== {name}")
        if name not in present:
            print(f"  not in the recording (no Motive rigid body '{name}' streaming)")
            continue
        try:
            if name == "Payload":
                res, t, R = calibrate_payload(rec, t0, t1, markers, cfg)
            else:
                res, t, R = calibrate_robot(rec, name, t0, t1, markers, cfg)
        except Skip as e:
            print(f"  not calibrated: {e}")
            results[name] = {"not_calibrated": str(e)}
            continue
        dp, da = versus_current(res["offset"].split(":")[0], t, R)
        res.update(vs_mocap_yaml_cm=round(dp, 1), vs_mocap_yaml_deg=round(da, 1))
        results[name] = res
        print(f"  differs from config/mocap.yaml by {dp:.1f} cm, {da:.1f} deg")
        if res["usable"]:
            lines.append(res["offset"])
    out_dir = os.path.join(G1, "calibration", "mocap_" + dt.datetime.fromtimestamp(t0).strftime("%Y-%m-%d"))
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, "calib_" + dt.datetime.fromtimestamp(t0).strftime("%H-%M-%S") + ".yaml")
    # numpy numbers -> plain ones (yaml cannot write numpy types)
    plain = json.loads(json.dumps({"recording": os.path.abspath(path), "settings": cfg, "results": results}, default=float))
    yaml.safe_dump(plain, open(out, "w"), sort_keys=False, default_flow_style=False)
    print(f"\nsaved {out}")
    if lines:
        print("usable lines for config/mocap.yaml (copy them in yourself):\n" + "\n".join(lines))
    else:
        print("nothing usable to copy into config/mocap.yaml")

main()
