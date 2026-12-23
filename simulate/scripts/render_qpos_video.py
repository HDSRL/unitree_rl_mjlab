#!/usr/bin/env python3
"""Render a coop sim run offline from its qpos log (RA-L ablation clips).

    MUJOCO_GL=egl python3 simulate/scripts/render_qpos_video.py SCENE.xml RUN.qpos OUT.mp4
        [--camera video_follow] [--size 1280x720] [--speed 1.0] [--start S] [--end S] [--label TEXT]

The simulator writes RUN.qpos when started with COOP_QPOS_LOG=RUN.qpos (main_multi.cc): int32 nq, then per frame
(30 Hz sim time) the time and qpos. Every frame: set qpos, mj_forward, render with the scene's camera, pipe to
ffmpeg (H.264). --speed 2 plays twice as fast (keeps every 2nd frame); --start / --end cut by sim time [s].
"""
import argparse
import os
import subprocess

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont


def read_qpos(path):
    raw = open(path, "rb").read()
    nq = int(np.frombuffer(raw[:4], dtype=np.int32)[0])
    data = np.frombuffer(raw[4:], dtype=np.float64)
    n = len(data) // (nq + 1)
    data = data[: n * (nq + 1)].reshape(n, nq + 1)
    return nq, data[:, 0], data[:, 1:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scene")
    ap.add_argument("qpos")
    ap.add_argument("out")
    ap.add_argument("--camera", default="video_follow")
    ap.add_argument("--size", default="1280x720")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--end", type=float, default=1e9)
    ap.add_argument("--label", default="")
    ap.add_argument("--offset", type=float, nargs=3, default=None,
                    help="move the video camera to this offset from the box (box frame at the start), looking at it")
    ap.add_argument("--frame-at", type=float, default=None, help="only write one PNG of this sim time to OUT")
    a = ap.parse_args()
    w, h = (int(v) for v in a.size.split("x"))

    m = mujoco.MjModel.from_xml_path(a.scene)
    m.vis.global_.offwidth = max(w, m.vis.global_.offwidth)
    m.vis.global_.offheight = max(h, m.vis.global_.offheight)
    if a.offset is not None:
        cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, a.camera)
        dd = np.array(a.offset)
        z = dd / np.linalg.norm(dd)
        x = np.cross([0.0, 0.0, 1.0], z)
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, np.column_stack([x, y, z]).flatten())
        m.cam_pos[cid] = dd     # body (box) frame, like the scene's camera
        m.cam_quat[cid] = quat
    d = mujoco.MjData(m)
    if a.offset is not None:
        mujoco.mj_setConst(m, d)   # recompute the world-frame cam_pos0 / cam_mat0 that trackcom uses
    nq, t, q = read_qpos(a.qpos)
    if nq != m.nq:
        raise SystemExit(f"qpos log has nq {nq}, the scene {m.nq}: wrong scene?")
    keep = (t >= a.start) & (t <= a.end)
    t, q = t[keep], q[keep]
    step = max(1, int(round(a.speed)))
    t, q = t[::step], q[::step]

    r = mujoco.Renderer(m, h, w)
    if a.frame_at is not None:
        i = int(np.argmin(np.abs(t - a.frame_at)))
        d.qpos[:] = q[i]
        mujoco.mj_forward(m, d)
        r.update_scene(d, camera=a.camera)
        Image.fromarray(r.render()).save(a.out)
        print("frame", t[i], "->", a.out)
        return
    font = None
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 28)
    except OSError:
        font = ImageFont.load_default()
    ff = subprocess.Popen(["nice", "-n", "19", "ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                           "-s", f"{w}x{h}", "-r", "30", "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "20",
                           "-pix_fmt", "yuv420p", a.out], stdin=subprocess.PIPE)
    t0 = t[0] if len(t) else 0.0
    for ti, qi in zip(t, q):
        d.qpos[:] = qi
        mujoco.mj_forward(m, d)
        r.update_scene(d, camera=a.camera)
        img = Image.fromarray(r.render())
        draw = ImageDraw.Draw(img)
        draw.text((20, h - 45), f"t = {ti - t0:5.1f} s" + (f"   ({a.speed:g}x)" if a.speed != 1 else ""), fill=(255, 255, 255), font=font)
        if a.label:
            draw.text((20, 15), a.label, fill=(255, 255, 255), font=font)
        ff.stdin.write(np.asarray(img).tobytes())
    ff.stdin.close()
    ff.wait()
    print(f"wrote {a.out}: {len(t)} frames, {len(t) / 30:.0f} s")


if __name__ == "__main__":
    main()
