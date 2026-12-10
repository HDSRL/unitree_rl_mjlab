#!/usr/bin/env python3
"""Quality of a recorded OptiTrack stream (coop_hw_mocap_record.py), as the coordinator would see it.

    deploy/robots/g1/scripts/coop_hw_mocap_quality.py MOCAP_CSV [START END]   (window HH:MM:SS, PC clock)

Per body (G1_A, G1_B, Payload): new poses per second, dropouts longer than 50 ms (the coordinator's
"lost"), the longest ones with their time, and the jumps the coordinator would reject (position or
rotation step larger than 3 cm / 5 deg plus 1 m/s / 120 deg/s times the gap); the noise; and the
payload relative to each torso (how much the attachment gives) and the distance between the torsos.
"""
import sys, datetime as dt
import numpy as np, pandas as pd
from scipy.spatial.transform import Rotation as Rot

NAMES = {0: "G1_A", 1: "G1_B", 2: "Payload"}
if len(sys.argv) not in (2, 4):
    sys.exit(__doc__)
c = pd.read_csv(sys.argv[1])
if len(sys.argv) == 4:
    day = dt.datetime.fromtimestamp(c.t_wall.min()).strftime("%Y-%m-%d")
    w = [dt.datetime.strptime(day + " " + s, "%Y-%m-%d %H:%M:%S").timestamp() for s in sys.argv[2:4]]
    c = c[(c.t_wall >= w[0]) & (c.t_wall <= w[1])]
t0 = c.t_mono.min()
T = c.t_mono.max() - t0
print("%.0f s from %s" % (T, dt.datetime.fromtimestamp(c.t_wall.min()).strftime("%H:%M:%S")))
new = {}
for i in (0, 1, 2):
    b = c[c.id == i].sort_values("t_mono")
    b = b[np.r_[True, np.diff(b.seq) != 0]]
    new[i] = b
    t = b.t_mono.to_numpy() - t0
    P = b[["px", "py", "pz"]].to_numpy()
    R = Rot.from_quat(b[["qx", "qy", "qz", "qw"]].to_numpy())
    gaps = np.diff(t)
    big = np.where(gaps > 0.05)[0]
    dp = np.linalg.norm(np.diff(P, axis=0), axis=1)
    dr = np.degrees((R[1:] * R[:-1].inv()).magnitude())
    rej = np.where((dp > 0.03 + np.minimum(gaps, 0.1)) | (dr > 5 + 120 * np.minimum(gaps, 0.1)))[0]
    ypr = R.as_euler("ZYX", degrees=True)
    print(f"{NAMES[i]:8s} {len(b) / T:6.1f} poses/s | dropouts > 50 ms: {len(big):3d} (total {gaps[big].sum():5.1f} s, "
          f"longest {1000 * gaps.max():5.0f} ms) | jumps rejected: {len(rej)} | noise std: "
          f"{1000 * P.std(0).max():.1f} mm, yaw {ypr[:, 0].std():.2f} pitch {ypr[:, 1].std():.2f} roll {ypr[:, 2].std():.2f} deg")
    for k in big[np.argsort(-gaps[big])][:3]:
        when = dt.datetime.fromtimestamp(b.t_wall.iloc[k]).strftime("%H:%M:%S")
        print(f"           dropout {1000 * gaps[k]:5.0f} ms at {when}, body at ({P[k, 0]:.2f}, {P[k, 1]:.2f}, {P[k, 2]:.2f})")
    for k in rej[:3]:
        when = dt.datetime.fromtimestamp(b.t_wall.iloc[k + 1]).strftime("%H:%M:%S")
        print(f"           rejected at {when}: step {1000 * dp[k]:.1f} mm, {dr[k]:.1f} deg")
tt = np.arange(0, T, 0.05)
def interp(i):
    b = new[i]
    t = b.t_mono.to_numpy() - t0
    return np.array([np.interp(tt, t, b[k].to_numpy()) for k in ("px", "py", "pz")]).T
pa, pb, pp = interp(0), interp(1), interp(2)
for nm, pt in (("G1_A", pa), ("G1_B", pb)):
    d = pp - pt
    dh = np.linalg.norm(d[:, :2], axis=1)
    print(f"Payload vs {nm}: horizontal {dh.mean():.3f} m (std {1000 * dh.std():.1f} mm, range {dh.min():.3f}-{dh.max():.3f}), "
          f"height diff {d[:, 2].mean():.3f} m (std {1000 * d[:, 2].std():.1f} mm)")
dab = np.linalg.norm((pa - pb)[:, :2], axis=1)
print(f"G1_A to G1_B: {dab.mean():.3f} m (std {1000 * dab.std():.1f} mm, range {dab.min():.3f}-{dab.max():.3f})")
