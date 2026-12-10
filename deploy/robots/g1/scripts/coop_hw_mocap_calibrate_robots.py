#!/usr/bin/env python3
"""Calibrate torso_offset_a / torso_offset_b (config/mocap.yaml) from each robot's own motion: no box.

    coop_hw_mocap_calibrate_robots.py MOCAP_CSV LOG_A LOG_B [START END]     (window HH:MM:SS, PC clock)

Record (coop_hw_mocap_record.py) while each robot, in Velocity, WITHOUT the box:
  1. stands still a few seconds,
  2. walks straight backward ~1 m and forward ~1 m, slowly (left stick only, forward/back),
  3. turns in place a full turn each way (right stick only).
The phases are found from the stick commands in the robot's g1_ctrl log. Then, per robot:
  yaw       the markers travel along the robot's heading when it walks straight forward:
            heading - rigid body yaw (+ the waist joint angle); backward walks are shown as a check
            (they drift sideways more)
  position  turning in place, the markers circle the robot's vertical axis (through the waist):
            the circle's center, seen from the rigid body
  height    standing still: the torso_link height from the legs' forward kinematics (lower foot on
            the floor), minus the marker height
  tilt      the IMU (pelvis roll, pitch) and the waist joint
No grasp or box assumption. Prints the mocap.yaml lines and how consistent each part was.
"""
import os, sys, datetime as dt
import numpy as np, pandas as pd, mujoco
from scipy.spatial.transform import Rotation as Rot

JOINTS = ["left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
          "left_ankle_pitch_joint", "left_ankle_roll_joint", "right_hip_pitch_joint", "right_hip_roll_joint",
          "right_hip_yaw_joint", "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
          "waist_yaw_joint", "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
          "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
          "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
          "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint"]
G1 = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
MODEL = os.path.join(G1, "../../../src/assets/robots/unitree_g1/xmls/g1_27dof.xml")
M = mujoco.MjModel.from_xml_path(MODEL)
MD = mujoco.MjData(M)

def fk(q):
    """torso_link (position, rotation) and foot sites in the pelvis frame, for policy-order joints q."""
    MD.qpos[:] = 0
    MD.qpos[3] = 1.0
    for i, j in enumerate(JOINTS):
        MD.qpos[M.jnt_qposadr[mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_JOINT, j)]] = q[i]
    mujoco.mj_kinematics(M, MD)
    tb = mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_BODY, "torso_link")
    feet = [MD.site_xpos[mujoco.mj_name2id(M, mujoco.mjtObj.mjOBJ_SITE, s)].copy() for s in ("left_foot", "right_foot")]
    return MD.xpos[tb].copy(), MD.xmat[tb].reshape(3, 3).copy(), feet

def load_robot(log):
    name = os.path.basename(log)
    start = dt.datetime.strptime(name[9:28], "%Y-%m-%d_%H-%M-%S").timestamp()
    cols = ["timestep", "command_vx", "command_vy", "command_yaw_rate"] + [f"joint_pos_{i}" for i in range(27)] + \
           ["imu_quat_w", "imu_quat_x", "imu_quat_y", "imu_quat_z"]
    d = pd.read_csv(log, usecols=cols, on_bad_lines="skip").dropna()
    d["t_wall"] = start + d.timestep
    return d

def segments(mask, t, min_s):
    out, i = [], 0
    while i < len(mask):
        if mask[i]:
            j = i
            while j + 1 < len(mask) and mask[j + 1]:
                j += 1
            if t[j] - t[i] >= min_s:
                out.append((i, j))
            i = j + 1
        else:
            i += 1
    return out

def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))

def calibrate(c, body_id, log, w):
    d = load_robot(log)
    b = c[c.id == body_id].sort_values("t_wall")
    b = b[np.r_[True, np.diff(b.seq) != 0]]
    if w:
        b = b[(b.t_wall >= w[0]) & (b.t_wall <= w[1])]
        d = d[(d.t_wall >= w[0]) & (d.t_wall <= w[1])]
    # only while the robot's log runs (Velocity): before it the robot may hang or stand in FixStand
    b = b[(b.t_wall >= d.t_wall.iloc[0]) & (b.t_wall <= d.t_wall.iloc[-1])]
    t = b.t_wall.to_numpy()
    P = b[["px", "py", "pz"]].to_numpy()
    RB = Rot.from_quat(b[["qx", "qy", "qz", "qw"]].to_numpy())
    yawB = np.unwrap(RB.as_euler("ZYX")[:, 0])
    # robot log on the mocap times (nearest earlier row)
    k = np.clip(np.searchsorted(d.t_wall.to_numpy(), t) - 1, 0, len(d) - 1)
    vx, vy, wz = (d[c_].to_numpy()[k] for c_ in ("command_vx", "command_vy", "command_yaw_rate"))
    waist = d["joint_pos_12"].to_numpy()[k]
    out = {}
    # 1. yaw from straight walking (skip the first 1 s of each: starting up)
    straight = (np.abs(vx) > 0.1) & (np.abs(vy) < 0.03) & (np.abs(wz) < 0.03)
    yaws = []
    for i, j in segments(straight, t, 2.0):
        i2 = np.searchsorted(t, t[i] + 1.0)
        if j - i2 < 50:
            continue
        disp = P[j, :2] - P[i2, :2]
        if np.linalg.norm(disp) < 0.3:
            continue
        heading = np.arctan2(disp[1], disp[0]) + (0.0 if vx[i2:j].mean() > 0 else np.pi)
        yt = heading + waist[i2:j].mean()                       # torso_link yaw = pelvis heading + waist
        yaws.append((wrap(yt - yawB[i2:j].mean()), np.linalg.norm(disp), "forward" if vx[i2:j].mean() > 0 else "backward"))
    if not yaws:
        sys.exit(f"body {body_id}: no straight walk of >= 0.3 m found (left stick forward/back only)")
    fwd = [y for y in yaws if y[2] == "forward"] or yaws        # backward walking drifts sideways more
    yaw_off = np.arctan2(np.mean([np.sin(y[0]) for y in fwd]), np.mean([np.cos(y[0]) for y in fwd]))
    out["yaw"] = (yaw_off, yaws)
    # 2. horizontal position from turning in place: circle fit (algebraic) of the marker positions
    turn = (np.abs(wz) > 0.2) & (np.abs(vx) < 0.03) & (np.abs(vy) < 0.03)
    offs, fits = [], []
    for i, j in segments(turn, t, 2.0):
        xy = P[i:j, :2]
        if np.ptp(yawB[i:j]) < np.radians(90):
            continue                                            # less than a quarter turn: too little
        A = np.c_[2 * xy, np.ones(len(xy))]
        sol, *_ = np.linalg.lstsq(A, (xy ** 2).sum(1), rcond=None)
        cen = sol[:2]
        rad = np.sqrt(sol[2] + cen @ cen)
        res = np.abs(np.linalg.norm(xy - cen, axis=1) - rad)
        # the axis seen from the marker pivot, in the rigid body's yaw frame
        v = cen - xy
        cy, sy = np.cos(-yawB[i:j]), np.sin(-yawB[i:j])
        offs.append(np.c_[cy * v[:, 0] - sy * v[:, 1], sy * v[:, 0] + cy * v[:, 1]].mean(0))
        fits.append((rad, 1000 * res.std(), np.degrees(np.ptp(yawB[i:j]))))
    if not offs:
        sys.exit(f"body {body_id}: no turn in place of >= 90 deg found (right stick only)")
    dxy = np.mean(offs, 0)
    out["xy"] = (dxy, offs, fits)
    # 3. height and tilt standing still
    still = (np.abs(vx) < 0.01) & (np.abs(vy) < 0.01) & (np.abs(wz) < 0.01)
    seg = segments(still, t, 2.0)
    if not seg:
        sys.exit(f"body {body_id}: no 2 s standing still found")
    i, j = max(seg, key=lambda s: s[1] - s[0])
    rows = d[(d.t_wall >= t[i]) & (d.t_wall <= t[j])]
    q = rows[[f"joint_pos_{n}" for n in range(27)]].median().to_numpy()
    Q = rows[["imu_quat_x", "imu_quat_y", "imu_quat_z", "imu_quat_w"]].to_numpy()
    Q = Q * np.sign(Q @ Q[0])[:, None]
    imu = Rot.from_quat(Q.mean(0) / np.linalg.norm(Q.mean(0)))
    tilt = (Rot.from_euler("Z", -imu.as_euler("ZYX")[0]) * imu).as_matrix()   # pelvis roll, pitch (no yaw)
    p_t, R_t, feet = fk(q)
    pelvis_h = -min((tilt @ f)[2] for f in feet)                 # lower foot on the floor
    torso_h = pelvis_h + (tilt @ p_t)[2]                         # torso_link height above the floor
    pB = np.median(P[i:j], 0)
    QB = b[["qx", "qy", "qz", "qw"]].to_numpy()[i:j]
    QB = QB * np.sign(QB @ QB[0])[:, None]
    RBs = Rot.from_quat(QB.mean(0) / np.linalg.norm(QB.mean(0)))
    yB = RBs.as_euler("ZYX")[0]
    # torso_link in the world: yaw = rigid body yaw + yaw offset, tilt from the IMU and the waist
    R_tilt = tilt @ R_t                                          # torso_link rotation, yaw of the pelvis removed
    psi_t = Rot.from_matrix(R_tilt).as_euler("ZYX")[0]
    R_wt = Rot.from_euler("Z", yB + yaw_off - psi_t).as_matrix() @ R_tilt
    p_wt = np.r_[pB[:2] + Rot.from_euler("Z", yB).apply(np.r_[dxy, 0.0])[:2], torso_h]
    R_off = RBs.inv() * Rot.from_matrix(R_wt)
    t_off = RBs.inv().apply(p_wt - pB)
    out["height"] = (torso_h, pB[2], pelvis_h, t[j] - t[i])
    return out, t_off, R_off.as_euler("ZYX", degrees=True)[::-1]

def main():
    if len(sys.argv) not in (4, 6):
        sys.exit(__doc__)
    c = pd.read_csv(sys.argv[1])
    w = None
    if len(sys.argv) == 6:
        day = dt.datetime.fromtimestamp(c.t_wall.min()).strftime("%Y-%m-%d")
        w = [dt.datetime.strptime(day + " " + s, "%Y-%m-%d %H:%M:%S").timestamp() for s in sys.argv[4:6]]
    lines = []
    for r, body, log in (("a", 0, sys.argv[2]), ("b", 1, sys.argv[3])):
        out, t_off, rpy = calibrate(c, body, log, w)
        yaw_off, yaws = out["yaw"]
        dxy, offs, fits = out["xy"]
        th, pz, ph, still_s = out["height"]
        print(f"robot {r.upper()}:")
        print("  yaw (straight walks): " + ", ".join(f"{np.degrees(y):+.1f} deg ({how}, {dist:.2f} m)" for y, dist, how in yaws) +
              f"  -> {np.degrees(yaw_off):+.1f} deg")
        print("  axis (turns in place): " + ", ".join(f"({100 * o[0]:+.1f}, {100 * o[1]:+.1f}) cm [radius {100 * f[0]:.1f} cm, "
              f"fit {f[1]:.1f} mm, {f[2]:.0f} deg]" for o, f in zip(offs, fits)) + f"  -> ({100 * dxy[0]:+.1f}, {100 * dxy[1]:+.1f}) cm")
        print(f"  height (standing {still_s:.0f} s): torso_link {th:.3f} m (pelvis {ph:.3f} m), markers {pz:.3f} m")
        lines.append(f"torso_offset_{r}: {{pos: [{t_off[0]:.4f}, {t_off[1]:.4f}, {t_off[2]:.4f}], "
                     f"rpy_deg: [{rpy[0]:.2f}, {rpy[1]:.2f}, {rpy[2]:.2f}]}}")
    print("\nconfig/mocap.yaml:")
    print("\n".join(lines))

main()
