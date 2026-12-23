#!/usr/bin/env python3
"""True clearance between the robots / box and the obstacles in a closed-loop run, from its saved state log.

    python3 deploy/robots/g1/nmpc/ablation/physical_clearance.py SCENE.xml RUN.qpos   (prints the minimum)
    from physical_clearance import min_clearance

The obstacles are visual only in the sim (no contact forces), so the coordinator's barrier geometry (robot =
0.25 m footprint circle, box = its real size) is the only safety measure in the log. This replays the logged
qpos and, every 0.1 s, computes with MuJoCo (mj_geomDistance) the distance between every COLLISION geom of the
two robots and the box (contype or conaffinity != 0: feet, legs, arms, hands, box) and every obstacle geom
(obstacle_* posts, bar_* bars). Negative = penetration (a real collision on hardware).
"""
import os
import sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../../../simulate/scripts")))
from render_qpos_video import read_qpos  # noqa: E402


def min_clearance(scene, qpos_file, t_start=None, every=3, margin=0.10):
    """Minimum signed distance [m] between the robots / box and the obstacles over the run (capped at `margin`).

    Uses MuJoCo's own collision detection (mj_fwdPosition), which handles mesh-vs-cylinder pairs correctly
    (mj_geomDistance returned 0 for those): in this OFFLINE copy of the model only, the obstacle geoms are made
    collidable with everything and get a detection margin, so every pair closer than `margin` produces a contact
    whose dist is the signed distance (negative = penetration). Contacts not involving an obstacle are ignored.
    """
    # a temporary copy of the scene (same folder: relative includes) with the obstacle geoms collidable and a
    # detection margin, compiled fresh (patching a compiled model is not enough: MuJoCo caches pair filters)
    import re
    import tempfile
    with open(scene) as f:
        xml = f.read()
    pat = r'(<geom name="(?:obstacle_\d+|bar_\d+)" [^>]*?)contype="0" conaffinity="0"'
    xml, n = re.subn(pat, rf'\1contype="1" conaffinity="1" margin="{margin}"', xml)
    fd, tmp = tempfile.mkstemp(suffix=".xml", dir=os.path.dirname(os.path.abspath(scene)))
    try:
        with os.fdopen(fd, "w") as f:
            f.write(xml)
        m = mujoco.MjModel.from_xml_path(tmp)
    finally:
        os.remove(tmp)
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "" for g in range(m.ngeom)]
    obs = [g for g, nm in enumerate(names) if re.fullmatch(r"(obstacle|bar)_\d+", nm)]
    if len(obs) != n:
        raise RuntimeError(f"made {n} obstacle geoms collidable but found {len(obs)}")
    is_obs = np.zeros(m.ngeom, dtype=bool)
    is_obs[obs] = True
    d = mujoco.MjData(m)
    _, t, q = read_qpos(qpos_file)
    if t_start is not None:
        keep = t >= t_start
        t, q = t[keep], q[keep]
    best, best_t, best_pair = margin, None, None
    series = []
    for k in range(0, len(t), every):
        d.qpos[:] = q[k]
        mujoco.mj_fwdPosition(m, d)
        frame_min = margin
        for c in d.contact[: d.ncon]:
            if is_obs[c.geom1] == is_obs[c.geom2]:
                continue
            g = c.geom2 if is_obs[c.geom1] else c.geom1
            o = c.geom1 if is_obs[c.geom1] else c.geom2
            if c.dist < frame_min:
                frame_min = c.dist
                if c.dist < best:
                    best, best_t, best_pair = c.dist, t[k], (
                        mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]), names[o])
        series.append((t[k], frame_min))
    return best, best_t, best_pair, np.array(series)


if __name__ == "__main__":
    b, bt, pair, _ = min_clearance(sys.argv[1], sys.argv[2])
    print(f"min clearance {b * 100:.1f} cm" + (f" at sim t = {bt:.1f} s between {pair}" if pair else " (>= 10 cm: nothing closer)"))
