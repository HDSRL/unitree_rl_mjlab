#!/usr/bin/env python3
"""Random forests for the RA-L comparison (ours vs CBF-QP only): the forest scenario with its 14 pillars moved.

    python3 deploy/robots/g1/nmpc/ablation/make_random_forest.py [--inflate M] SEED [SEED ...]

--inflate M: the controllers (CBFs) see every pillar M metres wider (the arms are not in the CBF model: elbows and
shoulders reach past the palm / torso / base shapes); the MuJoCo scene keeps the TRUE pillars, so
physical_clearance.py measures the real clearance. The scene is generated from the true radii first, then the
scenario file is rewritten with the inflated ones.

Same as forest.yaml: 14 pillars (radius 0.15-0.20 m, sphere centre at 0.85 m for the payload / hands, vertical
cylinder for the bases), the same path, goal and timing (10 m along x, box turns -20 deg, 72 s, run 80 s).
Only the positions change: x in [1.0, 9.6] m, y in [-1.8, 1.8] m, at least 0.8 m of free space between two
pillars (centre distance >= r1 + r2 + 0.8: the formation fits through any gap), no pillar within 0.8 m of the
start or the goal box position. Layouts are NOT filtered by whether a method succeeds.
Writes nmpc/scenarios/rforest_sSEED.yaml, its MuJoCo scene (make_coop_scene.py --video) and
log/coop_ablation/random_forest/layouts.png (top view of all requested layouts).
"""
import os
import subprocess
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SCEN = os.path.normpath(os.path.join(HERE, "../scenarios"))
REPO = os.path.normpath(os.path.join(HERE, "../../../../.."))
OUT = os.path.normpath(os.path.join(HERE, "../../log/coop_ablation/random_forest"))
N_OBS, GAP = 14, 0.8


def layout(seed):
    rng = np.random.default_rng(seed)
    obs = []
    tries = 0
    while len(obs) < N_OBS:
        tries += 1
        if tries > 100000:
            raise RuntimeError(f"seed {seed}: cannot place {N_OBS} pillars")
        x, y, r = rng.uniform(1.0, 9.6), rng.uniform(-1.8, 1.8), rng.uniform(0.15, 0.20)
        if np.hypot(x, y) < r + 0.8 or np.hypot(x - 10.0, y) < r + 0.8:
            continue
        if all(np.hypot(x - o[0], y - o[1]) >= r + o[3] + GAP for o in obs):
            obs.append((x, y, 0.85, r))
    return sorted(obs)


def main():
    args = sys.argv[1:]
    inflate = 0.0
    if args and args[0] == "--inflate":
        inflate = float(args[1])
        args = args[2:]
    seeds = [int(s) for s in args] or [1, 2]
    os.makedirs(OUT, exist_ok=True)
    fig, axs = plt.subplots(len(seeds), 1, figsize=(8, 2.0 * len(seeds)), squeeze=False)
    for ax, seed in zip(axs[:, 0], seeds):
        obs = layout(seed)
        name = f"rforest_s{seed}"
        with open(os.path.join(SCEN, name + ".yaml"), "w") as f:
            f.write(f"# Random forest, seed {seed} (make_random_forest.py): forest.yaml with its 14 pillars moved.\n")
            f.write("tsim: 80\nwaypoints:\n  - [10.0, 0.0, 0.85, -20, 72]   # same as forest\nobstacles:\n")
            for o in obs:
                f.write(f"  - [{o[0]:.3f}, {o[1]:.3f}, {o[2]:.2f}, {o[3]:.3f}]\n")
        subprocess.run([sys.executable, os.path.join(REPO, "simulate/scripts/make_coop_scene.py"), "--video",
                        os.path.join(SCEN, name + ".yaml")], check=True, stdout=subprocess.DEVNULL)
        if inflate > 0:   # the scene above has the true pillars; the controllers get the inflated ones
            with open(os.path.join(SCEN, name + ".yaml"), "w") as f:
                f.write(f"# Random forest, seed {seed} (make_random_forest.py --inflate {inflate}): forest.yaml with its 14\n"
                        f"# pillars moved. Radii here = TRUE + {inflate} m (arms not in the CBF model); the MuJoCo scene\n"
                        f"# scene_two_g1_coop_{name}.xml shows the TRUE pillars. Do not regenerate the scene from this file.\n")
                f.write("tsim: 80\nwaypoints:\n  - [10.0, 0.0, 0.85, -20, 72]   # same as forest\nobstacles:\n")
                for o in obs:
                    f.write(f"  - [{o[0]:.3f}, {o[1]:.3f}, {o[2]:.2f}, {o[3] + inflate:.3f}]\n")
        ax.plot([0, 10], [0, 0], "k--", lw=1, label="reference path")
        for o in obs:
            ax.add_patch(plt.Circle((o[0], o[1]), o[3], color="#c0392b"))
            ax.add_patch(plt.Circle((o[0], o[1]), o[3] + 0.25, fill=False, ls=":", color="#c0392b", lw=0.8))
        ax.plot([0, 10], [0, 0], "s", color="#f2a600", ms=8, label="start / goal")
        ax.set_aspect("equal")
        ax.set_xlim(-0.8, 10.8)
        ax.set_ylim(-2.1, 2.1)
        ax.set_title(f"{name}: 14 pillars (dotted: + robot footprint)", fontsize=10)
        ax.grid(True, color="#eeeeee")
        print("wrote", name)
    axs[0, 0].legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, f"layouts_s{seeds[0]}-{seeds[-1]}.png"), dpi=150)


if __name__ == "__main__":
    main()
