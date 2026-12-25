#!/usr/bin/env python3
"""Three G1s carrying a triangular board (3-robot milestone): scenario YAML -> MuJoCo scene.

    python3 simulate/scripts/make_coop3_scene.py deploy/robots/g1/nmpc/scenarios/NAME.yaml

Writes src/assets/robots/unitree_g1/xmls/scene_three_g1_coop_NAME.xml for unitree_mujoco_multi3 (SIM_MAX_G1 = 3).
Geometry = coop_geom_n.hpp with R = 3: robot i (prefix a_, b_, c_) faces direction a_i = 120 i deg and stands at
-0.53 (cos a_i, sin a_i); the board is an equilateral prism, inradius 0.31 m (edge 1.07 m: the palms 6 cm inside each
edge), 4 cm thick, 1.5 kg,
its centre 3 cm above the palm plane (0.85 m), resting on the six palms (hand-contact robot model) and held by six
tape welds (tape_1L .. tape_3R; the simulator sticks them where the hands are at the grasp, they tear above
tape_limit_N). The scenario's obstacles are drawn as posts (visual only, like the two-robot scenes); the scenario
frame is the world frame (the board starts at the origin). A box-following camera (video_follow) is the start camera.
"""
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "../.."))
XML_DIR = os.path.join(REPO, "src/assets/robots/unitree_g1/xmls")
D, RIN, Z0, DZ, THICK, MASS = 0.50, 0.36, 0.83, 0.085, 0.04, 1.5
# D: robots placed 0.50 m from the centre (they settle ~5 cm further out); RIN: board inradius; Z0: palm plane in the
# carry pose (measured 0.83 m); DZ: board centre above it. The palms are tilted 45 deg (cradle): their contact surfaces
# are ~6 cm above the palm points (two-robot calibration: the 16.5 cm box rests with its centre 0.14 m above them), so
# the board starts with its underside 6.5 cm above the palm points, just above where it rests (it settled at ~8 cm).
ROBOTS = "abc"


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    path = sys.argv[1]
    scen = yaml.safe_load(open(path))
    name = os.path.splitext(os.path.basename(path))[0]
    mass = float((scen.get("sim_box") or {}).get("mass", MASS))  # scenario may set sim_box: {mass: KG} (mass ablation)
    lines = []
    w = lines.append
    w(f'<mujoco model="three_g1_coop_{name}">')
    w(f'  <!-- GENERATED from {os.path.relpath(path, REPO)} by simulate/scripts/make_coop3_scene.py. Three G1s carrying a')
    w('       triangular board (coop_geom_n.hpp, R = 3). Angles in DEGREES. -->')
    w('  <option timestep="0.002"/>')
    w('  <statistic center="0 0 0.8" extent="2.0"/>')
    w('  <visual>')
    w('    <headlight diffuse="0.6 0.6 0.6" ambient="0.1 0.1 0.1" specular="0.9 0.9 0.9"/>')
    w('    <rgba haze="0.15 0.25 0.35 1"/>')
    w('    <global cameraid="0" azimuth="-120" elevation="-25"/>')
    w('  </visual>')
    w('  <asset>')
    w('    <model name="g1" file="scene_g1_27dof_handcontact.xml"/>')
    w('    <texture type="skybox" builtin="gradient" rgb1="0.55 0.7 0.85" rgb2="0.95 0.97 1.0" width="512" height="3072"/>')
    w('    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" markrgb="0.8 0.8 0.8" width="300" height="300"/>')
    w('    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>')
    # triangular prism: vertices at the circumradius 2 RIN, in the directions a_i (opposite robot i's edge)
    verts = []
    for z in (-THICK / 2, THICK / 2):
        for i in range(3):
            a = 2 * math.pi * i / 3
            verts += [2 * RIN * math.cos(a), 2 * RIN * math.sin(a), z]
    w('    <mesh name="board" vertex="' + " ".join(f"{v:.4f}" for v in verts) + '"/>')
    w('  </asset>')
    w('  <worldbody>')
    w('    <light pos="1.5 0 3.5" dir="0 0 -1" directional="true"/>')
    w('    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>')
    for i, r in enumerate(ROBOTS):
        a = 2 * math.pi * i / 3
        w(f'    <frame name="robot_{r}" pos="{-D * math.cos(a):.4f} {-D * math.sin(a):.4f} 0" euler="0 0 {math.degrees(a):.1f}">')
        w(f'      <attach model="g1" body="pelvis" prefix="{r}_"/>')
        w('    </frame>')
    w('    <!-- Waist roll/pitch are locked on our G1. Dummy joints keep motor slots 13/14 for each robot\'s bridge. -->')
    for r in ROBOTS:
        for j in ("roll", "pitch"):
            w(f'    <body name="{r}_waist_{j}" pos="0 0 20"><inertial pos="0 0 0" mass="1e-03" diaginertia="1e-03 1e-03 1e-03"/>'
              f'<joint name="{r}_waist_{j}_joint"/></body>')
    # board + the video camera (box-following, 'trackcom') looking at it from video_camera (board frame)
    off = np.array(scen.get("video_camera", [-1.6, -3.0, 1.9]), dtype=float)
    zc = off / np.linalg.norm(off)
    xc = np.cross([0.0, 0.0, 1.0], zc)
    xc /= np.linalg.norm(xc)
    yc = np.cross(zc, xc)
    w(f'    <body name="payload" pos="0 0 {Z0:.4f}">')
    w('      <freejoint name="payload_free"/>')
    w(f'      <camera name="video_follow" mode="trackcom" pos="{off[0]:.3f} {off[1]:.3f} {off[2]:.3f}" '
      f'xyaxes="{xc[0]:.4f} {xc[1]:.4f} {xc[2]:.4f} {yc[0]:.4f} {yc[1]:.4f} {yc[2]:.4f}" fovy="50"/>')
    w(f'      <geom name="payload_box" type="mesh" mesh="board" pos="0 0 {DZ:.3f}" mass="{mass}" rgba="0.93 0.69 0.13 1" '
      'contype="3" conaffinity="3" friction="0.8 0.005 0.0001"/>')
    w('    </body>')
    # scenario: obstacles (posts) and the reference path (dots), as make_coop_scene.py draws them
    for k, o in enumerate(scen.get("obstacles") or [], start=1):
        x, y, z, rad = o[:4]
        half = (z + rad) / 2
        # cbf_inflate: the scenario's radii are the CBF radii = TRUE + inflate (arms are not in the CBF model, as
        # make_random_forest.py --inflate); the scene shows the TRUE posts
        rad -= float(scen.get("cbf_inflate", 0.0))
        w(f'    <geom name="obstacle_{k}" type="cylinder" pos="{x:.3f} {y:.3f} {half:.3f}" size="{rad:.3f} {half:.3f}" '
          'rgba="0.78 0.18 0.18 0.55" contype="0" conaffinity="0"/>')
    w('  </worldbody>')
    w('  <custom>')
    w(f'    <numeric name="tape_limit_N" data="{(scen.get("sim_tape") or {}).get("limit_N", 30.0)}"/>')
    w('  </custom>')
    # tape compliance: softer than the two-robot scenes (0.05): six palms of three robots on one rigid board are more
    # over-constrained than four palms of two, so the same small hand mismatches give larger forces
    tape_sr = (scen.get("sim_tape") or {}).get("solref", [0.2, 1.0])
    w('  <equality>')
    w(f'    <weld name="payload_stand" body1="payload" anchor="0 0 {Z0:.3f}"/>')
    for i, r in enumerate(ROBOTS):
        for side, sname in (("L", "left"), ("R", "right")):
            w(f'    <weld name="tape_{i + 1}{side}" body1="{r}_{sname}_wrist_yaw_link" body2="payload" solref="{tape_sr[0]} {tape_sr[1]}" active="false"/>')
    w('  </equality>')
    w('  <actuator>')
    for r in ROBOTS:
        for j in ("roll", "pitch"):
            w(f'    <motor name="{r}_waist_{j}" joint="{r}_waist_{j}_joint" ctrlrange="-25 25"/>')
    w('  </actuator>')
    w('  <sensor>')
    for r in ROBOTS:
        for j in ("roll", "pitch"):
            w(f'    <jointpos name="{r}_waist_{j}_pos" joint="{r}_waist_{j}_joint"/>')
        for j in ("roll", "pitch"):
            w(f'    <jointvel name="{r}_waist_{j}_vel" joint="{r}_waist_{j}_joint"/>')
        for j in ("roll", "pitch"):
            w(f'    <jointactuatorfrc name="{r}_waist_{j}_torque" joint="{r}_waist_{j}_joint"/>')
    w('  </sensor>')
    w('</mujoco>')
    out = os.path.join(XML_DIR, f"scene_three_g1_coop_{name}.xml")
    open(out, "w").write("\n".join(lines) + "\n")
    import mujoco   # check that it compiles, and that the video camera is camera 0
    m = mujoco.MjModel.from_xml_path(out)
    cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "video_follow")
    if cam != 0:
        xml = open(out).read()
        open(out, "w").write(xml.replace('global cameraid="0"', f'global cameraid="{cam}"'))
    print(f"wrote {os.path.relpath(out, REPO)} (nq {m.nq}, {m.nbody} bodies, video camera {cam})")


if __name__ == "__main__":
    main()
