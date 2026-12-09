#!/usr/bin/env python3
"""Write the MuJoCo scene of a cooperative-NMPC scenario.

    python3 simulate/scripts/make_coop_scene.py deploy/robots/g1/nmpc/scenarios/corner.yaml

reads the scenario (obstacles, payload waypoints) and writes
src/assets/robots/unitree_g1/xmls/scene_two_g1_coop_<name>.xml from the template
scene_two_g1_coop.xml (robots, box, welds), replacing the part between the SCENARIO markers:
  - each obstacle as a red pillar (radius r, up to the top of its sphere) and, on the floor,
    the base safety margin of the NMPC (r + rho_B + delta_V = r + 0.30 m)
  - the payload reference path as dots on the floor, waypoints as green discs
The obstacles are visual only (no collisions): they exist for the NMPC's barriers.
Optional scenario key sim_grasp: position makes the four palm-to-box welds position-only
(MuJoCo torquescale = 0: a ball joint at each grasp point, the palm may rotate on the box).
Default (rigid): full welds, the rigid grasp of the NMPC model. This changes the sim only.
"""
import math
import os
import re
import sys

import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
XML_DIR = os.path.join(REPO, "src", "assets", "robots", "unitree_g1", "xmls")
TEMPLATE = os.path.join(XML_DIR, "scene_two_g1_coop.xml")
START = (0.0, 0.0)          # payload start (po0 in coop_nmpc_params.hpp)
BASE_MARGIN = 0.25 + 0.05   # rho_B + delta_V (coop_nmpc_params.hpp)


def scenario_block(scen):
    lines = ["    <!-- SCENARIO BEGIN (written by simulate/scripts/make_coop_scene.py) -->"]
    for i, (x, y, z, r) in enumerate(scen.get("obstacles", []) or []):
        top = z + r
        lines.append(f'    <geom name="obstacle_{i + 1}" type="cylinder" pos="{x:.3f} {y:.3f} {top / 2:.3f}" '
                     f'size="{r:.3f} {top / 2:.3f}" rgba="0.78 0.18 0.18 0.55" contype="0" conaffinity="0"/>')
        lines.append(f'    <geom name="obstacle_{i + 1}_margin" type="cylinder" pos="{x:.3f} {y:.3f} 0.001" '
                     f'size="{r + BASE_MARGIN:.3f} 0.001" rgba="0.78 0.18 0.18 0.12" contype="0" conaffinity="0"/>')
    # Reference path: dots every 0.2 m, a disc at every waypoint (bigger at the goal).
    pts = [START] + [(w[0], w[1]) for w in scen["waypoints"]]
    k = 0
    for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / 0.2))
        for j in range(n):
            s = j / n
            lines.append(f'    <geom name="path_{k}" type="sphere" pos="{x0 + s * (x1 - x0):.3f} {y0 + s * (y1 - y0):.3f} 0.004" '
                         f'size="0.015" rgba="0.5 0.5 0.5 0.8" contype="0" conaffinity="0"/>')
            k += 1
    for i, (x, y) in enumerate(pts[1:]):
        rad = 0.10 if i == len(pts) - 2 else 0.06
        lines.append(f'    <geom name="waypoint_{i + 1}" type="cylinder" pos="{x:.3f} {y:.3f} 0.002" '
                     f'size="{rad:.2f} 0.002" rgba="0.2 0.6 0.2 0.8" contype="0" conaffinity="0"/>')
    lines.append("    <!-- SCENARIO END -->")
    return "\n".join(lines)


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    path = sys.argv[1]
    with open(path) as f:
        scen = yaml.safe_load(f)
    name = scen.get("name") or os.path.splitext(os.path.basename(path))[0]
    with open(TEMPLATE) as f:
        xml = f.read()
    begin = xml.index("    <!-- SCENARIO BEGIN")
    end = xml.index("<!-- SCENARIO END -->") + len("<!-- SCENARIO END -->")
    xml = xml[:begin] + scenario_block(scen) + xml[end:]
    # Viewer camera: centered on the path and obstacles.
    xs = [START[0]] + [w[0] for w in scen["waypoints"]] + [o[0] for o in scen.get("obstacles", []) or []]
    ys = [START[1]] + [w[1] for w in scen["waypoints"]] + [o[1] for o in scen.get("obstacles", []) or []]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    extent = max(max(xs) - min(xs), max(ys) - min(ys)) / 2 + 1.5
    xml = re.sub(r'<statistic [^>]*/>', f'<statistic center="{cx:.2f} {cy:.2f} 0.8" extent="{extent:.2f}"/>', xml, count=1)
    xml = xml.replace('<mujoco model="two_g1_coop">', f'<mujoco model="two_g1_coop_{name}">', 1)
    grasp = scen.get("sim_grasp", "rigid")
    if grasp == "position":
        n = 0
        for h in ["1L", "1R", "2L", "2R"]:
            xml, k = re.subn(rf'(<weld name="grasp_{h}"[^>]*?) active="false"/>', r'\1 torquescale="0" active="false"/>', xml)
            n += k
        assert n == 4, "grasp welds not found in the template"
    elif grasp != "rigid":
        sys.exit(f"sim_grasp must be rigid or position, not {grasp}")
    xml = xml.replace("  <!-- Two G1s carrying a box:",
                      f"  <!-- GENERATED from {os.path.relpath(path, REPO)} by simulate/scripts/make_coop_scene.py: edit the scenario, not this file.\n"
                      "       Two G1s carrying a box:", 1)
    out = os.path.join(XML_DIR, f"scene_two_g1_coop_{name}.xml")
    with open(out, "w") as f:
        f.write(xml)
    print(f"wrote {os.path.relpath(out, REPO)}")


if __name__ == "__main__":
    main()
