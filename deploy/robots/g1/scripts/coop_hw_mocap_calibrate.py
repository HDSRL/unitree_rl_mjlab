#!/usr/bin/env python3
"""Calibrate config/mocap.yaml (torso_offset_a, torso_offset_b, payload_offset) from a still window.

Needs a window (~20 s or more) where both robots stand in Velocity, hands in the carry pose, the box
on their palms, nobody touching, while the mocap logger records:
    coop_hw_mocap_calibrate.py MOCAP_CSV LOG_A LOG_B START END
  MOCAP_CSV  deploy/robots/g1/log/mocap/mocap_<date>.csv (the mocap logger)
  LOG_A/B    deploy/robots/g1/log/deployment/velocity_<date>_a.csv / _b.csv (g1_ctrl, robot a / b)
  START/END  the window, PC clock, HH:MM:SS
How: the payload frame is the palm plane 0.2225 m below the Payload pivot (pivot at the center of
the box's top face), x from robot A to robot B. Each palm must be at the box's grasp point (the
NMPC's r_h). The robots' forward kinematics (same model as g1_ctrl) give each palm relative to the
torso_link; the IMU gives the torso tilt. Fitting each torso's yaw and position so that its two palms
land on their grasp points gives torso_link in the world, hence its offset in the rigid body.
Assumes rigid body G1_A is on robot a (g1_ctrl --robot a).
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
PAYLOAD_DROP = 0.0825 + 0.14          # top-face pivot -> palm plane (box half height + CARRY_BOX_DZ)
R_GRASP = {"a": [(-0.25, 0.13, 0.0), (-0.25, -0.13, 0.0)],   # NMPC grasp points (left, right), payload frame
           "b": [(0.25, -0.13, 0.0), (0.25, 0.13, 0.0)]}

def mean_rot(q_xyzw):
    q = q_xyzw * np.sign(q_xyzw @ q_xyzw[0])[:, None]        # same hemisphere, then average
    return Rot.from_quat(q.mean(0) / np.linalg.norm(q.mean(0)))

def window_times(day, a, b):
    f = lambda s: dt.datetime.strptime(day + " " + s, "%Y-%m-%d %H:%M:%S").timestamp()
    return f(a), f(b)

def mocap_pose(c, body_id, t0, t1):
    b = c[(c.id == body_id) & (c.t_wall >= t0) & (c.t_wall <= t1)]
    if len(b) < 100: sys.exit(f"mocap body {body_id}: only {len(b)} poses in the window")
    P = b[["px", "py", "pz"]].to_numpy()
    Q = b[["qx", "qy", "qz", "qw"]].to_numpy()
    # Robust: drop poses more than 3 deg / 1 cm from the median (OptiTrack's one-frame tilts when a
    # marker is mislabeled), then average.
    R0 = mean_rot(Q)
    for _ in range(2):
        keep = (np.degrees((Rot.from_quat(Q) * R0.inv()).magnitude()) < 3.0) & \
               (np.linalg.norm(P - np.median(P, 0), axis=1) < 0.01)
        R0 = mean_rot(Q[keep])
    print(f"   body {body_id}: {keep.sum()} of {len(b)} poses used ({len(b) - keep.sum()} outliers dropped)")
    return np.median(P[keep], 0), R0, P[keep].std(0)

def robot_fk(log, t0, t1):
    name = os.path.basename(log)                               # velocity_YYYY-MM-DD_HH-MM-SS_x.csv
    start = dt.datetime.strptime(name[9:28], "%Y-%m-%d_%H-%M-%S").timestamp()
    cols = ["timestep"] + [f"joint_pos_{i}" for i in range(27)] + ["imu_quat_w", "imu_quat_x", "imu_quat_y", "imu_quat_z"]
    d = pd.read_csv(log, usecols=cols, on_bad_lines="skip").dropna()
    tw = start + d.timestep.to_numpy()        # g1_ctrl's timestep: seconds since the log started (also in trimmed copies)
    d = d[(tw >= t0) & (tw <= t1)]
    if len(d) < 50: sys.exit(f"{name}: only {len(d)} rows in the window (robot not in Velocity then?)")
    q = d[[f"joint_pos_{i}" for i in range(27)]].median().to_numpy()
    imu = mean_rot(d[["imu_quat_x", "imu_quat_y", "imu_quat_z", "imu_quat_w"]].to_numpy())
    m = mujoco.MjModel.from_xml_path(MODEL); md = mujoco.MjData(m)
    md.qpos[:] = 0; md.qpos[3] = 1.0
    for i, j in enumerate(JOINTS):
        md.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]] = q[i]
    mujoco.mj_kinematics(m, md)
    site = lambda s: md.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, s)].copy()
    tb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "torso_link")
    p_t, R_t = md.xpos[tb].copy(), md.xmat[tb].reshape(3, 3).copy()        # torso_link in the pelvis frame
    palms_t = [R_t.T @ (site(s) - p_t) for s in ("left_palm", "right_palm")]  # palms in the torso_link frame
    # pelvis tilt (roll, pitch) from the IMU, yaw removed: torso_link tilt = that * R_t
    yaw = imu.as_euler("ZYX")[0]
    tilt = Rot.from_euler("Z", -yaw) * imu
    feet_z = [(tilt.as_matrix() @ site(s))[2] for s in ("left_foot", "right_foot")]
    return palms_t, p_t, R_t, tilt.as_matrix(), -min(feet_z), len(d)

def main():
    if len(sys.argv) != 6: sys.exit(__doc__)
    mocap_csv, log_a, log_b, ta, tb = sys.argv[1:]
    day = os.path.basename(log_a)[9:19]
    t0, t1 = window_times(day, ta, tb)
    c = pd.read_csv(mocap_csv)
    body = {k: mocap_pose(c, i, t0, t1) for k, i in (("a", 0), ("b", 1), ("p", 2))}
    print(f"window {ta}-{tb} ({t1 - t0:.0f} s); mocap noise (std, mm): " +
          ", ".join(f"{k} {1000 * np.linalg.norm(body[k][2]):.1f}" for k in body))
    # Payload frame: palm plane below the pivot; x from A to B
    pP, RP, _ = body["p"]
    ab = body["b"][0] - body["a"][0]
    yaw_ab = np.arctan2(ab[1], ab[0])
    o_pos = np.array([0.0, 0.0, -PAYLOAD_DROP])
    yaw_body = RP.as_euler("ZYX")[0]
    o_yaw = np.degrees(np.arctan2(np.sin(yaw_ab - yaw_body), np.cos(yaw_ab - yaw_body)))
    R_payload = RP * Rot.from_euler("Z", o_yaw, degrees=True)
    p_payload = pP + RP.apply(o_pos)
    out = {"payload_offset": (o_pos, (0.0, 0.0, o_yaw))}
    print(f"payload frame (palm plane): ({p_payload[0]:.3f}, {p_payload[1]:.3f}, {p_payload[2]:.3f}) m, "
          f"x along A -> B ({np.degrees(yaw_ab):.1f} deg)")
    for r, log in (("a", log_a), ("b", log_b)):
        palms_t, p_t, R_t, tilt, pelvis_h, n = robot_fk(log, t0, t1)
        targets = [p_payload + R_payload.apply(np.array(g)) for g in R_GRASP[r]]
        # torso_link world rotation = Rz(psi) * tilt * R_t; fit psi from the left-right palm direction
        Rtilt = tilt @ R_t
        v_fk = Rtilt @ (palms_t[0] - palms_t[1]); v_w = targets[0] - targets[1]
        psi = np.arctan2(v_w[1], v_w[0]) - np.arctan2(v_fk[1], v_fk[0])
        R_wt = Rot.from_euler("Z", psi).as_matrix() @ Rtilt
        p_wt = np.mean([targets[h] - R_wt @ palms_t[h] for h in (0, 1)], 0)
        res = [100 * np.linalg.norm(R_wt @ palms_t[h] + p_wt - targets[h]) for h in (0, 1)]
        spacing_fk = 100 * np.linalg.norm(palms_t[0] - palms_t[1])
        pB, RB, _ = body[r]
        R_off = RB.inv() * Rot.from_matrix(R_wt)
        t_off = RB.inv().apply(p_wt - pB)
        rpy = R_off.as_euler("ZYX", degrees=True)[::-1]         # roll, pitch, yaw
        out[f"torso_offset_{r}"] = (t_off, tuple(rpy))
        # independent check: pelvis height from mocap + FK vs from the feet on the floor
        p_pelvis = p_wt - R_wt @ (R_t.T @ p_t)
        print(f"robot {r.upper()} ({n} samples): palms on their grasp points within {res[0]:.1f} / {res[1]:.1f} cm "
              f"(palm spacing FK {spacing_fk:.1f} cm, grasp 26.0) | pelvis height: mocap {p_pelvis[2]:.3f} m, "
              f"from the feet {pelvis_h:.3f} m (diff {100 * (p_pelvis[2] - pelvis_h):+.1f} cm)")
    print("\nconfig/mocap.yaml:")
    for k in ("torso_offset_a", "torso_offset_b", "payload_offset"):
        p, rpy = out[k]
        print(f"{k}: {{pos: [{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}], rpy_deg: [{rpy[0]:.2f}, {rpy[1]:.2f}, {rpy[2]:.2f}]}}")

main()
