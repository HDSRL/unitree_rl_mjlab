#!/usr/bin/env python3
"""Closed-loop ablation figures (RA-L), in the look of the ADMM paper's ablation figures (bold serif titles and
labels, lines with hollow markers, boxed legends, grid, shaded events, red x at contacts / stops).

    python3 deploy/robots/g1/nmpc/ablation/closed_loop_metrics.py   # first: per-step metrics
    python3 deploy/robots/g1/nmpc/ablation/plot_closed_loop.py

Reads deploy/robots/g1/log/coop_ablation/closed_loop/<study>_<label>.csv, writes fig_cl_*.png / .pdf there.
Missing runs are left out of a figure.
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
D = os.path.normpath(os.path.join(HERE, "../../log/coop_ablation/closed_loop"))

# categorical colours in a fixed order (validated default palette); "ours" is always the first
C = ["#257de0", "#f47230", "#00b894", "#f2a600", "#6a4ce2", "#ee7fac", "#008a17", "#ec4647"]
MARKERS = ["o", "s", "d", "^", "v", "p", "h", ">"]
plt.rcParams.update({
    "font.family": "serif", "font.serif": ["Times New Roman", "Times", "Nimbus Roman", "DejaVu Serif"],
    "mathtext.fontset": "stix", "font.size": 10, "axes.titlesize": 12, "axes.titleweight": "bold",
    "axes.labelsize": 11, "axes.labelweight": "bold", "axes.linewidth": 0.8, "axes.grid": True,
    "grid.color": "#d9d9d9", "grid.linewidth": 0.6, "xtick.direction": "in", "ytick.direction": "in",
    "xtick.top": True, "ytick.right": True, "lines.linewidth": 1.8, "lines.markersize": 5,
    "legend.frameon": True, "legend.edgecolor": "black", "legend.fancybox": False, "legend.fontsize": 9,
    "legend.framealpha": 1.0, "savefig.dpi": 300, "savefig.bbox": "tight",
})


def load(study, label):
    f = os.path.join(D, f"{study}_{label}.csv")
    return pd.read_csv(f) if os.path.exists(f) else None


def series(ax, runs, col, ylabel, title, logy=False, every_s=5.0, limit=None, limit_label=None, mark_neg=False,
           smooth_s=0.0):
    """runs: list of (legend, dataframe). One line with hollow markers per run; optional dashed limit line;
    mark_neg: red x where the value first goes below 0 (contact); a black x where the run was stopped."""
    for i, (name, m) in enumerate(runs):
        if m is None or len(m) == 0:
            continue
        t, y = m["t"].values, m[col].values
        if smooth_s > 0:   # moving average over smooth_s seconds (e.g. forces oscillating with the gait)
            n = max(1, int(round(smooth_s / max(np.median(np.diff(t)), 1e-3))))
            y = pd.Series(y).rolling(n, min_periods=1, center=True).mean().values
        step = max(1, int(round(every_s / max(np.median(np.diff(t)), 1e-3))))
        ax.plot(t, y, color=C[i], marker=MARKERS[i], markevery=step, markerfacecolor="white",
                markeredgewidth=1.4, label=name, zorder=3)
        if mark_neg and np.any(y < 0):
            k = int(np.argmax(y < 0))
            ax.plot(t[k], y[k], "x", color="red", markersize=12, markeredgewidth=3, zorder=5)
        # safety stop: where the run ended held (the last block of monitor holds at the end of the log); a hold the
        # run recovered from is not marked
        held = m["ok"].isin([2, 3, 5]).values
        if held[-1]:
            k = len(held) - 1
            while k > 0 and held[k - 1]:
                k -= 1
            ax.plot(t[k], y[k], "X", color="black", markersize=10, zorder=5)
    if limit is not None:   # the limit's name goes in the legend (a label on the plot would sit on the data)
        ax.axhline(limit, color="black", ls="--", lw=1.2, zorder=2, label=limit_label)
    if logy:
        ax.set_yscale("log")
        ax.grid(True, which="minor", color="#eeeeee", lw=0.4)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel(ylabel)
    ax.set_title(title)


def legend_markers(ax, contact=False, stop=False, **kw):
    h, l = ax.get_legend_handles_labels()
    if contact:
        h.append(plt.Line2D([], [], ls="", marker="x", color="red", markersize=10, markeredgewidth=3))
        l.append("Contact")
    if stop:
        h.append(plt.Line2D([], [], ls="", marker="X", color="black", markersize=9))
        l.append("Safety stop")
    ax.legend(h, l, **kw)


def shade(ax, m, cond, label, color="#bbbbbb"):
    """Grey bands where cond(m) holds (e.g. the formation near an obstacle), labelled once."""
    if m is None:
        return
    on = cond(m).values
    t = m["t"].values
    start = None
    first = True
    for k in range(len(t)):
        if on[k] and start is None:
            start = t[k]
        if (not on[k] or k == len(t) - 1) and start is not None:
            ax.axvspan(start, t[k], color=color, alpha=0.35, lw=0, zorder=1, label=label if first else None)
            first = False
            start = None


def save(fig, name):
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(D, f"{name}.{ext}"))
    plt.close(fig)
    print("wrote", name)


def fig_A():
    runs = [(f"K = {k}" + (" (ours)" if k == 6 else ""), load("A", f"K{k}")) for k in (6, 0, 2, 10, 14)]
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4), layout="constrained")
    series(ax[0], runs, "solve_ms", "Solve time (ms)", "NMPC Solve Time", limit=100, limit_label="10 Hz budget")
    legend_markers(ax[0], ncol=2, loc="best")
    series(ax[1], runs, "clr_box", "Clearance (m)", "Payload-Obstacle Clearance", mark_neg=True, limit=0)
    legend_markers(ax[1], contact=True, ncol=2, loc="best")
    save(fig, "fig_cl_A_obstacles")


def fig_B():
    runs = [(f"M = {k}" + (" (ours)" if k == 4 else ""), load("B", f"M{k}")) for k in (4, 1, 2, 6, 8)]
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4), layout="constrained")
    series(ax[0], runs, "clr_box", "Clearance (m)", "Payload-Obstacle Clearance", mark_neg=True, limit=0)
    legend_markers(ax[0], contact=True, ncol=2, loc="best")
    series(ax[1], runs, "err_pos", "Error (m)", "Payload Position Error")
    legend_markers(ax[1], ncol=2, loc="best")
    save(fig, "fig_cl_B_spheres")


def fig_C():
    runs = [(f"N = {k}" + (" (ours)" if k == 20 else ""), load("C", f"N{k}")) for k in (20, 5, 10, 15, 30)]
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4), layout="constrained")
    series(ax[0], runs, "solve_ms", "Solve time (ms)", "NMPC Solve Time", limit=100, limit_label="10 Hz budget")
    legend_markers(ax[0], ncol=2, loc="best")
    series(ax[1], runs, "err_pos", "Error (m)", "Payload Position Error")
    legend_markers(ax[1], ncol=2, loc="best")
    save(fig, "fig_cl_C_horizon")


def fig_D():
    full = load("D", "s9_full")
    fig, ax = plt.subplots(2, 2, figsize=(10, 6.4), layout="constrained")
    series(ax[0, 0], [("All CBFs (ours)", full), ("No payload-obstacle CBF (II)", load("D", "s9_noII"))], "clr_box",
           "Clearance (m)", "Payload-Obstacle Clearance", mark_neg=True, limit=0)
    legend_markers(ax[0, 0], contact=True, loc="best")
    series(ax[0, 1], [("All CBFs (ours)", full), ("No base-obstacle CBF (V)", load("D", "s9_noVo"))], "clr_base",
           "Clearance (m)", "Base-Obstacle Clearance", mark_neg=True, limit=0)
    legend_markers(ax[0, 1], contact=True, loc="best")
    series(ax[1, 0], [("All CBFs (ours)", full), ("No workspace CBF (IV)", load("D", "s9_noIV"))], "ws",
           r"Workspace value $e^{\top} P\, e$", "Hand Workspace", limit=1, limit_label="workspace boundary")
    legend_markers(ax[1, 0], stop=True, loc="best")
    series(ax[1, 1], [("All CBFs (ours)", full), ("No palm-orientation CBF (VI)", load("D", "s9_noVI"))], "palm_deg",
           "Angle (deg)", "Palm Orientation", limit=25, limit_label="25 deg limit")
    legend_markers(ax[1, 1], stop=True, loc="best")
    save(fig, "fig_cl_D_cbf_types")

    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4), layout="constrained")
    duck = [("All CBFs (ours)", load("D", "duck_all")), ("No payload-obstacle CBF (II)", load("D", "duck_noII"))]
    series(ax[0], duck, "clr_box", "Clearance (m)", "Payload-Bar Clearance", mark_neg=True, limit=0)
    legend_markers(ax[0], contact=True, loc="best")
    series(ax[1], duck, "contact_N", "Force (N)", "Payload-Bar Contact Force")
    legend_markers(ax[1], loc="best")
    save(fig, "fig_cl_D_duck")


def fig_E():
    runs = [(f"{k} ms" + (" (ours)" if k == 0 else ""), load("E", f"d{k}_r2")) for k in (0, 100, 200, 300)]   # repeat 2: quiet machine
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4), layout="constrained")
    series(ax[0], runs, "err_pos", "Error (m)", "Payload Position Error")
    legend_markers(ax[0], stop=True, loc="best")
    series(ax[1], runs, "ws", r"Workspace value $e^{\top} P\, e$", "Hand Workspace", limit=1, limit_label="workspace boundary")
    legend_markers(ax[1], stop=True, loc="best")
    save(fig, "fig_cl_E_delay")


def fig_E8():
    """Delay on the figure 8 (the mass study's path): all 3 repeats of each delay as time series (one colour per delay),
    a black X where a run ended held by a safety monitor; summary table over the repeats in delay_eight_summary.md."""
    delays = (0, 100, 200, 300, 500)
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6), layout="constrained")
    for i, k in enumerate(delays):
        for r in (1, 2, 3):
            m = load("E8", f"d{k}_r{r}")
            if m is None:
                continue
            t = m["t"].values
            n = max(1, int(round(1.0 / max(np.median(np.diff(t)), 1e-3))))
            for a, y in ((ax[0], m["err_pos"].values),
                         (ax[1], pd.Series(m["tape_N"].values).rolling(n, min_periods=1, center=True).mean().values)):
                a.plot(t, y, color=C[i], lw=1.1, alpha=0.9, zorder=3,
                       label=(f"{k} ms" + (" (no delay)" if k == 0 else "")) if r == 1 else None)
                held = m["ok"].isin([2, 3, 5]).values
                if held[-1]:                       # the run ended held: mark where the final hold began
                    j = len(held) - 1
                    while j > 0 and held[j - 1]:
                        j -= 1
                    a.plot(t[j], y[j], "X", color="black", markersize=9, zorder=5)
    ax[0].set(xlabel="Time (s)", ylabel="Error (m)", title="Payload Position Error (3 runs per delay)")
    ax[1].set(xlabel="Time (s)", ylabel="Force (N, 1 s average)", title="Largest Hand-Box (Tape) Force")
    for a in ax:
        legend_markers(a, stop=True, loc="best")
    save(fig, "fig_cl_E8_delay_eight")
    rows = ["| delay | runs completed | payload RMS [cm] (mean +- sd) | payload max [cm] | max tape force [N] |",
            "|---|---|---|---|---|"]
    for k in delays:
        ms = [m for r in (1, 2, 3) if (m := load("E8", f"d{k}_r{r}")) is not None]
        if not ms:
            continue
        done = [m for m in ms if not m["ok"].isin([2, 3, 5]).any() and m["t"].max() > 125]
        rms = np.array([np.sqrt(np.mean(m["err_pos"] ** 2)) for m in ms]) * 100
        mx = np.array([m["err_pos"].max() for m in ms]) * 100
        tape = max(m["tape_N"].max() for m in ms)
        rows.append(f"| {k} ms | {len(done)}/{len(ms)} | {rms.mean():.1f} +- {rms.std():.1f} | {mx.mean():.1f} +- {mx.std():.1f} | {tape:.0f} |")
    open(os.path.join(D, "delay_eight_summary.md"), "w").write("\n".join(rows) + "\n")
    print("\n".join(rows))


def fig_F():
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4), layout="constrained")
    for a, scen, title in ((ax[0], "forest", "Forest (14 obstacles)"), (ax[1], "slalom", "Slalom")):
        ours = load("F", f"{scen}_ours")
        shade(a, ours, lambda m: m["clr_box"] < 0.3, "Near obstacle")
        series(a, [("CBF-NMPC (ours)", ours),
                   ("MPC + CBF-QP filter", load("F", f"{scen}_cbfqp")),
                   ("CBF-QP + MPC (Kim et al.)", load("F", f"{scen}_kim")),
                   ("CBF-QP only", load("F", f"{scen}_qponly"))], "err_pos", "Error (m)",
               f"Payload Position Error: {title}", mark_neg=False)
        legend_markers(a, stop=True, loc="best")
    save(fig, "fig_cl_F_baseline")


def fig_M():
    runs = [(f"{k} kg", load("M", f"{k}kg")) for k in (2, 4, 6, 8)]
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.4), layout="constrained")
    series(ax[0], runs, "err_pos", "Error (m)", "Payload Position Error", every_s=10)
    legend_markers(ax[0], ncol=2, loc="best")
    series(ax[1], runs, "tape_N", "Force (N)", "Largest Hand-Box (Tape) Force", every_s=10, limit=30,
           limit_label="tape tears")
    legend_markers(ax[1], ncol=2, loc="best")
    save(fig, "fig_cl_M_mass")


if __name__ == "__main__":
    for f in (fig_A, fig_B, fig_C, fig_D, fig_E, fig_E8, fig_F, fig_M):
        try:
            f()
        except Exception as e:   # a missing run must not stop the other figures
            print(f.__name__, "skipped:", e)
