#!/usr/bin/env python3
"""Calibrate payload_offset (config/mocap.yaml) from the box alone: no robots, no grasp assumption.

    coop_hw_mocap_calibrate_payload.py MOCAP_CSV START END [LONG_SIDE_YAW_DEG]   (window HH:MM:SS)

Record a few seconds (coop_hw_mocap_record.py) with the box lying flat on the floor or a table, its
long side along a tape line whose direction in Motive is LONG_SIDE_YAW_DEG (default 0: Motive's +x;
the box's "x" is the direction from robot A's end to robot B's end, so put robot A's end at the start
of the line). The Payload pivot must be at the center of the box's top face. The NMPC payload frame
is then 0.2225 m below the pivot (box half height 0.0825 + the palm plane 0.14 under the box center),
level, x along the long side: this prints payload_offset for that.
"""
import sys, datetime as dt
import numpy as np, pandas as pd
from scipy.spatial.transform import Rotation as Rot

if len(sys.argv) not in (4, 5):
    sys.exit(__doc__)
c = pd.read_csv(sys.argv[1])
day = dt.datetime.fromtimestamp(c.t_wall.min()).strftime("%Y-%m-%d")
w = [dt.datetime.strptime(day + " " + s, "%Y-%m-%d %H:%M:%S").timestamp() for s in sys.argv[2:4]]
long_yaw = float(sys.argv[4]) if len(sys.argv) == 5 else 0.0
b = c[(c.id == 2) & (c.t_wall >= w[0]) & (c.t_wall <= w[1])]
if len(b) < 100:
    sys.exit(f"only {len(b)} Payload poses in the window")
Q = b[["qx", "qy", "qz", "qw"]].to_numpy()
Q = Q * np.sign(Q @ Q[0])[:, None]
R0 = Rot.from_quat(Q.mean(0) / np.linalg.norm(Q.mean(0)))
keep = np.degrees((Rot.from_quat(Q) * R0.inv()).magnitude()) < 3.0
Qk = Q[keep]
RB = Rot.from_quat(Qk.mean(0) / np.linalg.norm(Qk.mean(0)))
want = Rot.from_euler("Z", long_yaw, degrees=True)          # the payload frame: level, x along the long side
R_off = RB.inv() * want
rpy = R_off.as_euler("ZYX", degrees=True)[::-1]
# the drop to the palm plane is along the WORLD vertical (box level): express it in the rigid body frame
drop = RB.inv().apply([0.0, 0.0, -0.2225])
print(f"{keep.sum()} of {len(b)} poses; rigid body yaw {RB.as_euler('ZYX', degrees=True)[0]:.1f}, "
      f"tilt {np.degrees(np.arccos(np.clip(RB.as_matrix()[2, 2], -1, 1))):.1f} deg (box lying flat: should be ~0)")
print("config/mocap.yaml:")
print(f"payload_offset: {{pos: [{drop[0]:.4f}, {drop[1]:.4f}, {drop[2]:.4f}], rpy_deg: [{rpy[0]:.2f}, {rpy[1]:.2f}, {rpy[2]:.2f}]}}")
