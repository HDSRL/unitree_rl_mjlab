#!/usr/bin/env python3
"""Tables (markdown) and figures (PNG) of the RA-L ablations from deploy/robots/g1/log/coop_ablation/results_*.csv.

    python3 deploy/robots/g1/nmpc/ablation/summarize_ablations.py

Writes deploy/robots/g1/log/coop_ablation/summary.md and fig_*.png. Works on partial results (missing studies
are skipped).
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.normpath(os.path.join(HERE, "../../log/coop_ablation"))

# default categorical palette, fixed order (dataviz skill, light mode)
SLOTS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
TEXT2 = "#666666"
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.edgecolor": "#bbbbbb", "axes.labelcolor": "#191919", "xtick.color": TEXT2,
                     "ytick.color": TEXT2, "axes.grid": True, "grid.color": "#eeeeee", "lines.linewidth": 2,
                     "lines.markersize": 6, "legend.frameon": False})


def load(study):
    p = os.path.join(RES, f"results_{study}.csv")
    if not os.path.exists(p):
        return None
    d = pd.read_csv(p)
    d["variant"] = d["tag"].str.replace(f"{study}_", "", n=1, regex=False)
    d["ok"] = (d["solved"] == d["steps"])
    return d


def md_table(d, cols, names=None):
    names = names or cols
    out = "| " + " | ".join(names) + " |\n|" + "---|" * len(cols) + "\n"
    for _, r in d.iterrows():
        cells = []
        for c in cols:
            v = r[c]
            if isinstance(v, float):
                cells.append(f"{v:.3g}" if abs(v) < 1000 else f"{v:.0f}")
            else:
                cells.append(str(v))
        out += "| " + " | ".join(cells) + " |\n"
    return out + "\n"


def line_plot(ax, d, x, y, by, xlabel, ylabel, title, logy=False):
    for i, (key, g) in enumerate(d.groupby(by, sort=False)):
        g = g.sort_values(x)
        c = SLOTS[i % len(SLOTS)]
        ax.plot(g[x], g[y], "-o", color=c, label=str(key), markeredgecolor="white", markeredgewidth=1)
        if d[by].nunique() <= 4:   # direct label at the line end
            ax.annotate(str(key), (g[x].iloc[-1], g[y].iloc[-1]), xytext=(4, 0), textcoords="offset points",
                        va="center", fontsize=8, color="#191919")
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.set_title(title, loc="left", fontsize=10)
    if logy:
        ax.set_yscale("log")
    if d[by].nunique() > 4:
        ax.legend(fontsize=7, loc="upper left", bbox_to_anchor=(1.0, 1.0))
    elif d[by].nunique() > 1:
        ax.legend(fontsize=8)


md = ["# RA-L ablations: results\n",
      "All runs: `--ideal` loop (the NMPC with an ideal plant: the commanded bases and hands happen exactly), one CPU "
      "core, IPOPT + MA57, the deployed 4 iterations per solve unless 'converged' (tol 1e-6, at most 100 iterations). "
      "Clearances are from the real geometry (box size, palm sphere, robot footprint), all obstacles, no margins: "
      "negative = contact. ws_max > 1: a hand outside its workspace ellipsoid.\n"]

# ------------------------------------------------------------ A: obstacles
A = load("obstacles")
Ac = load("obstacles_conv")
if A is not None:
    A["K"] = A["slots"]
    md.append("## A. Number of obstacle slots (obstacle CBFs) vs solve time\n")
    md.append(md_table(A.sort_values(["scenario", "K"]),
                       ["scenario", "K", "barriers", "constraints", "solved", "steps", "solve_med_ms", "solve_p95_ms",
                        "solve_max_ms", "track_pos_rms_m", "clr_box_min", "clr_hand_min", "clr_base_min"],
                       ["scenario", "slots K", "barriers/node", "constraints", "solved", "steps", "median ms", "p95 ms",
                        "max ms", "track rms m", "min box clr m", "min hand clr m", "min base clr m"]))
    fig, axs = plt.subplots(1, 2 if Ac is not None else 1, figsize=(8 if Ac is not None else 4.5, 3.2), squeeze=False)
    line_plot(axs[0][0], A, "K", "solve_med_ms", "scenario", "obstacle slots K", "median solve time [ms]",
              "4 IPOPT iterations (deployed)")
    if Ac is not None:
        Ac["K"] = Ac["slots"]
        md.append("Converged solves (forest):\n\n")
        md.append(md_table(Ac.sort_values("K"), ["K", "barriers", "solved", "solve_med_ms", "solve_p95_ms", "solve_max_ms"],
                           ["slots K", "barriers/node", "solved", "median ms", "p95 ms", "max ms"]))
        line_plot(axs[0][1], Ac, "K", "solve_med_ms", "scenario", "obstacle slots K", "median solve time [ms]",
                  "converged (tol 1e-6)")
    for ax in axs[0]:
        ax.set_ylim(bottom=0)
        ax.axhline(100, color=TEXT2, lw=1, ls="--")
    fig.tight_layout()
    fig.savefig(os.path.join(RES, "fig_A_obstacles.png"), dpi=200)
    plt.close(fig)

# ------------------------------------------------------------ B: payload pieces
Bd = load("spheres")
if Bd is not None:
    pieces = {"nominal4": 4, "S1x1": 1, "S2x1": 2, "S2x2": 4, "S3x2": 6, "S4x2": 8, "S4x3": 12}
    Bd["pieces"] = Bd["variant"].map(pieces)
    md.append("## B. Payload collision pieces (Type II)\n")
    md.append("Each grid piece is the smallest flattened ellipsoid (0.15 m tall) that covers its cell of the box; "
              "`nominal4` = the deployed 4 pieces (0.23 m wide, a bit larger than the 2x2 rule).\n\n")
    md.append(md_table(Bd.sort_values(["scenario", "pieces"]),
                       ["scenario", "variant", "pieces", "barriers", "solved", "steps", "solve_med_ms", "solve_p95_ms",
                        "track_pos_rms_m", "final_err_m", "clr_box_min", "viol_box"],
                       ["scenario", "variant", "pieces", "barriers/node", "solved", "steps", "median ms", "p95 ms",
                        "track rms m", "final err m", "min box clr m", "box contact steps"]))
    g = Bd[Bd["variant"] != "nominal4"]
    fig, axs = plt.subplots(1, 3, figsize=(11, 3.2))
    line_plot(axs[0], g, "pieces", "solve_med_ms", "scenario", "payload pieces M", "median solve time [ms]", "Solve time")
    line_plot(axs[1], g, "pieces", "clr_box_min", "scenario", "payload pieces M", "min box-obstacle clearance [m]",
              "Conservatism (larger = farther than needed)")
    line_plot(axs[2], g, "pieces", "track_pos_rms_m", "scenario", "payload pieces M", "payload tracking RMS [m]",
              "Tracking")
    fig.tight_layout()
    fig.savefig(os.path.join(RES, "fig_B_spheres.png"), dpi=200)
    plt.close(fig)

# ------------------------------------------------------------ C: horizon
C = load("horizon")
Cc = load("horizon_conv")
if C is not None:
    md.append("## C. Prediction horizon N (Ts = 0.1 s)\n")
    md.append(md_table(C.sort_values(["scenario", "N"]),
                       ["scenario", "N", "variables", "constraints", "solved", "steps", "solve_med_ms", "solve_p95_ms",
                        "solve_max_ms", "track_pos_rms_m", "track_rot_rms_deg", "final_err_m", "clr_box_min",
                        "clr_base_min", "ws_max"],
                       ["scenario", "N", "variables", "constraints", "solved", "steps", "median ms", "p95 ms", "max ms",
                        "track rms m", "rot rms deg", "final err m", "min box clr m", "min base clr m", "ws max"]))
    if Cc is not None:
        md.append("Converged solves (advisor):\n\n")
        md.append(md_table(Cc.sort_values("N"), ["N", "solved", "solve_med_ms", "solve_p95_ms", "solve_max_ms",
                                                  "track_pos_rms_m", "final_err_m"],
                           ["N", "solved", "median ms", "p95 ms", "max ms", "track rms m", "final err m"]))
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    line_plot(axs[0], C, "N", "solve_med_ms", "scenario", "horizon N (steps of 0.1 s)", "median solve time [ms]",
              "Solve time")
    axs[0].axhline(100, color=TEXT2, lw=1, ls="--")
    axs[0].annotate("10 Hz budget", (C["N"].min(), 100), xytext=(0, 3), textcoords="offset points", fontsize=8, color=TEXT2)
    axs[0].get_legend().remove()
    # right: hand-workspace violations (steps outside the ellipsoid), where the horizon shows
    line_plot(axs[1], C, "N", "viol_ws", "scenario", "horizon N (steps of 0.1 s)", "steps with a hand outside its workspace",
              "Constraint violations (4 IPOPT iterations)")
    fig.tight_layout()
    fig.savefig(os.path.join(RES, "fig_C_horizon.png"), dpi=200)
    plt.close(fig)

# ------------------------------------------------------------ D: drop one barrier type
D = load("drop")
if D is not None:
    md.append("## D. Leave out one barrier type\n")
    md.append("Types: I hand-torso, II payload-obstacle, III hand-obstacle, IV hand workspace, Vo base-obstacle, "
              "Vb base-base, VI palm orientation. Counts = control steps with contact / outside the limit.\n\n")
    md.append(md_table(D.sort_values(["scenario", "variant"]),
                       ["scenario", "variant", "solved", "steps", "solve_med_ms", "track_pos_rms_m", "final_err_m",
                        "clr_box_min", "clr_hand_min", "clr_base_min", "clr_bb_min", "clr_torso_min", "ws_max",
                        "palm_max_deg", "viol_box", "viol_hand", "viol_base", "viol_ws", "viol_palm"],
                       ["scenario", "variant", "solved", "steps", "median ms", "track rms m", "final err m", "box clr",
                        "hand clr", "base clr", "base-base clr", "hand-torso clr", "ws max", "palm max deg", "box hits",
                        "hand hits", "base hits", "ws out", "palm over"]))

# ------------------------------------------------------------ F: baselines
F = load("baseline")
if F is not None:
    md.append("## F. Baselines: CBFs in the horizon vs a zero-horizon CBF-QP\n")
    md.append("`nmpc_cbf` = ours (barriers at all 20 steps). `cbf_first_step` = the same NMPC with barriers only on the "
              "first step. `mpc_plus_cbfqp` = the NMPC without any barrier, its first input filtered by a one-step CBF-QP "
              "(all barrier types, linearized at the nominal input; qpOASES), the layered structure of Kim et al. "
              "`mpc_plus_cbfqp_exact` = the same filter re-linearized up to 5 times (an SQP: the one-step CBF condition of "
              "the nonlinear model). `QP true viol` = the largest violation of the one-step rows at the applied input.\n\n")
    md.append(md_table(F.sort_values(["scenario", "variant"]),
                       ["scenario", "variant", "solved", "qp_fails", "steps", "solve_med_ms", "qp_med_ms", "qp_true_viol",
                        "track_pos_rms_m", "final_err_m", "clr_box_min", "clr_hand_min", "clr_base_min", "ws_max",
                        "palm_max_deg", "viol_box", "viol_hand", "viol_base", "viol_ws"],
                       ["scenario", "variant", "solved", "QP fails", "steps", "NMPC median ms", "QP median ms", "QP true viol",
                        "track rms m", "final err m", "box clr", "hand clr", "base clr", "ws max", "palm max deg",
                        "box hits", "hand hits", "base hits", "ws out"]))

# ------------------------------------------------------------ E: latency
E = load("latency")
if E is not None:
    md.append("## E. Command latency and packet loss (coordinator -> each robot)\n")
    md.append("`ideal` = the usual plant. `d0` = the link plant with no delay (each robot moves with its own copy of the "
              "command, box fitted to the palms): the reference row for the others. `dK` = every command K steps "
              "(K x 100 ms) late. `D{max}_p{loss}` = each command late by a random 0..max steps, lost with probability "
              "loss, hold last; mean of 3 seeds (worst in brackets). strain = largest palm distance from the rigid "
              "fit (how hard the robots pull the box apart).\n\n")
    E["group"] = E["variant"].str.replace(r"_s\d+$", "", regex=True)
    agg = E.groupby(["scenario", "group"], sort=False).agg(
        runs=("tag", "count"), solved=("solved", "mean"), steps=("steps", "first"),
        track=("track_pos_rms_m", "mean"), track_worst=("track_pos_rms_m", "max"),
        final=("final_err_m", "mean"), strain=("strain_max_m", "mean"), strain_worst=("strain_max_m", "max"),
        ws=("ws_max", "mean"), ws_worst=("ws_max", "max"), clr_box=("clr_box_min", "min"),
        clr_base=("clr_base_min", "min"), palm=("palm_max_deg", "max")).reset_index()
    md.append(md_table(agg, ["scenario", "group", "runs", "solved", "steps", "track", "track_worst", "final", "strain",
                             "strain_worst", "ws", "ws_worst", "clr_box", "clr_base", "palm"],
                       ["scenario", "case", "runs", "solved", "steps", "track rms m", "(worst)", "final err m",
                        "strain max m", "(worst)", "ws max", "(worst)", "min box clr", "min base clr", "palm max deg"]))
    fx = E[E["variant"].str.match(r"^d\d+$")].copy()
    if len(fx):
        fx["delay_ms"] = fx["variant"].str[1:].astype(int) * 100
        fig, axs = plt.subplots(1, 2, figsize=(8, 3.2))
        line_plot(axs[0], fx, "delay_ms", "track_pos_rms_m", "scenario", "command delay [ms]", "payload tracking RMS [m]",
                  "Tracking vs fixed delay")
        line_plot(axs[1], fx, "delay_ms", "strain_max_m", "scenario", "command delay [ms]",
                  "max grasp strain [m]", "Robots pulling the box apart")
        fig.tight_layout()
        fig.savefig(os.path.join(RES, "fig_E_latency.png"), dpi=200)
        plt.close(fig)

with open(os.path.join(RES, "summary.md"), "w") as f:
    f.write("\n".join(md))
print("wrote", os.path.join(RES, "summary.md"))
