#!/usr/bin/env python3
"""Mass ablation (RA-L): the closed-loop MuJoCo runs of the mass_* scenarios (two walking G1s on the v2.5 policy,
taped box, the kinematic NMPC that does not know the mass). Reads the newest sim log of each scenario in
deploy/robots/g1/log/coop_nmpc/ and writes log/coop_ablation/summary_mass.md and fig_mass.png.

    python3 deploy/robots/g1/nmpc/ablation/summarize_mass.py
"""
import glob
import os
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.normpath(os.path.join(HERE, "../../log/coop_nmpc"))
OUT = os.path.normpath(os.path.join(HERE, "../../log/coop_ablation"))
SLOTS = ["#257de0", "#f47230"]
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": "#eeeeee", "lines.linewidth": 2, "legend.frameon": False})

rows = []
for f in sorted(glob.glob(os.path.join(LOGS, "sim_mass_*.csv"))):
    if re.search(r"_(layout|obstacles)\.csv$", f):
        continue
    m = re.match(r"sim_mass_(advisor|eight)_([0-9p]+)kg_(.*)\.csv", os.path.basename(f))
    if not m:
        continue
    d = pd.read_csv(f)
    run = d[d["ok"] >= 0]
    if len(run) == 0:
        continue
    pos_err = np.sqrt((run["x54"] - run["ref0"]) ** 2 + (run["x55"] - run["ref1"]) ** 2 + (run["x56"] - run["ref2"]) ** 2)
    hand_err = []
    for h in ["1L", "1R", "2L", "2R"]:
        hand_err.append(np.sqrt(sum((run[f"cmd_{h}_{a}"] - run[f"meas_{h}_{a}"]) ** 2 for a in "xyz")))
    hand_err = np.max(np.vstack(hand_err), axis=0)
    tape = run[[f"tape_f_{h}" for h in ["1L", "1R", "2L", "2R"]]].max(axis=1)
    broken = run[[f"tape_broken_{h}" for h in ["1L", "1R", "2L", "2R"]]].max().max()
    rows.append(dict(path=m.group(1), mass=float(m.group(2).replace("p", ".")), stamp=m.group(3), file=f,
                     steps=len(run), solved=int((run["ok"] == 1).sum()), t_end=run["t"].max(),
                     ref_end=run["ref_time"].max() if "ref_time" in run else np.nan,
                     solve_med=run["solve_ms"].median(), track_rms=float(np.sqrt(np.mean(pos_err ** 2))),
                     track_max=float(pos_err.max()), final_err=float(pos_err.iloc[-1]),
                     z_err_mean=float((run["x56"] - run["ref2"]).mean()),
                     tilt_max=float(run["box_tilt_deg"].max()), hand_err_rms=float(np.sqrt(np.mean(hand_err ** 2))),
                     hand_err_max=float(hand_err.max()), tape_max=float(tape.max()), tape_broken=int(broken),
                     pelvis_z_min=float(min(run["pelvis_z_1"].min(), run["pelvis_z_2"].min()))))
if not rows:
    raise SystemExit("no sim_mass_* logs")
R = pd.DataFrame(rows).sort_values(["path", "mass", "stamp"]).groupby(["path", "mass"]).tail(1)   # newest per case

cols = ["path", "mass", "steps", "solved", "t_end", "solve_med", "track_rms", "track_max", "final_err", "z_err_mean",
        "tilt_max", "hand_err_rms", "hand_err_max", "tape_max", "tape_broken", "pelvis_z_min"]
names = ["path", "box kg", "NMPC steps", "solved", "ran to s", "solve median ms", "box tracking RMS m", "max m",
         "final err m", "mean height err m", "max box tilt deg", "palm cmd-vs-reached RMS m", "max m", "max tape N",
         "tape torn", "lowest pelvis m"]
md = ["# Mass ablation (MuJoCo, closed loop)\n",
      "Two G1s (v2.5 policy) carry the taped box; the NMPC is kinematic and does not know the mass. Only the sim box "
      "mass changes. Tape tears above 30 N for 10 ms. `palm cmd-vs-reached` = how far each palm is from where the "
      "NMPC sends it (the policy sagging under load).\n",
      "| " + " | ".join(names) + " |", "|" + "---|" * len(names)]
for _, r in R.iterrows():
    md.append("| " + " | ".join(f"{r[c]:.3g}" if isinstance(r[c], float) else str(r[c]) for c in cols) + " |")
md.append("\nLogs:\n")
for _, r in R.iterrows():
    md.append(f"- {r['path']} {r['mass']:g} kg: `{os.path.basename(r['file'])}`")
with open(os.path.join(OUT, "summary_mass.md"), "w") as f:
    f.write("\n".join(md) + "\n")

fig, axs = plt.subplots(1, 3, figsize=(11, 3.2))
R["completed"] = R["t_end"] >= R.groupby("path")["t_end"].transform("max") - 1.0   # ran the whole scenario
for i, (path, g) in enumerate(R.groupby("path")):
    done = g[g["completed"]]
    stopped = g[~g["completed"]]
    for ax, y, lab in zip(axs, ["track_rms", "hand_err_rms", "tape_max"],
                          ["box tracking RMS [m] (completed runs)", "palm command-vs-reached RMS [m]", "max tape force [N]"]):
        ax.plot(done["mass"], done[y], "-o", color=SLOTS[i], label=path, markeredgecolor="white")
        if len(stopped) and y != "track_rms":   # a stopped run's tracking is not comparable
            ax.plot(stopped["mass"], stopped[y], "x", color=SLOTS[i], markersize=8, mew=2,
                    label=f"{path}: stopped by a safety layer")
        ax.set_xlabel("box mass [kg] (unmodeled)")
        ax.set_ylabel(lab)
        ax.annotate(path, (done["mass"].iloc[-1], done[y].iloc[-1]), xytext=(4, 0), textcoords="offset points",
                    fontsize=8, va="center")
axs[2].axhline(30, color="#666666", lw=1, ls="--")
axs[2].annotate("tape tears", (R["mass"].min(), 30), xytext=(0, 3), textcoords="offset points", fontsize=8, color="#666666")
axs[1].legend(fontsize=7)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig_mass.png"), dpi=200)
print("wrote", os.path.join(OUT, "summary_mass.md"))
