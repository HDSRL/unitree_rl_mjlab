"""HTML report of one cooperative-NMPC run (g1_coop_nmpc log): interactive plotly figures, one page.

    python3 scripts/plot_coop_nmpc.py deploy/robots/g1/log/coop_nmpc/<run>.csv
    -> logs/coop_nmpc_reports/<run>_report.html   (open it in a browser: zoom, hover, hide traces)

The log has one row per NMPC step: t, ok, solve_ms, iters, x0..x65 (state), u0..u35 (inputs),
h0..h68 (barriers), gres, ref0..ref17 (payload reference), then extras (sim: palms, forces, tape;
all: hand commands, measured palms, mocap health). ok: 1 sent, 0 solve failed (stand still),
2 paused by the grasp monitor, 3 command held by the command monitor, 5 held without a good mocap
measurement, -1 the final row. Shadow runs log what the NMPC would have sent (the robots held).
Same style as scripts/plot_deployment.py (the low-level logs). No MATLAB or CasADi needed.
"""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import plotly.graph_objects as go
from plotly.subplots import make_subplots

HANDS = ("1L", "1R", "2L", "2R")                 # robot A left/right, robot B left/right
OK_NAMES = {1: "sent", 0: "solve failed (stand)", 2: "paused: grasp monitor", 3: "held: command monitor",
            5: "held: no good mocap"}
# Barriers in the formulation's order (6 obstacle slots, 4 payload pieces): class -> columns
BARRIERS = {"I hand-torso": range(0, 4), "II payload-obstacle": range(4, 28), "III hand-obstacle": range(28, 52),
            "IV hand workspace": range(52, 56), "V base-obstacle / base-base": range(56, 69)}
COLORS = {"A": "#1f77b4", "B": "#ff7f0e", "box": "#2ca02c", "ref": "#7f7f7f"}


def load(csv: Path) -> pd.DataFrame:
    d = pd.read_csv(csv)
    d = d[d.ok != -1].copy()                     # the final row holds only the last state
    d["tr"] = d.t - d.t.iloc[0]
    return d


def summary(d: pd.DataFrame, name: str) -> list[tuple[str, str]]:
    run = d[d.ok.isin([0, 1, 2, 3, 5])]
    po = d[["x54", "x55", "x56"]].to_numpy()
    err = 100 * np.linalg.norm(po - d[["ref0", "ref1", "ref2"]].to_numpy(), axis=1)
    mode = "hardware" if name.startswith("hw_") else "simulation"
    if "_shadow" in name:
        mode += ", SHADOW (robots held; commands logged, not sent)"
    rows = [("Run", name), ("Mode", mode), ("Duration", f"{d.tr.iloc[-1]:.1f} s, {len(d)} NMPC steps"),
            ("Solves", f"{(run.ok == 1).sum()} {'computed (shadow: not sent)' if '_shadow' in name else 'sent'} / {len(run)} steps; solve time median "
                       f"{d.solve_ms[d.ok == 1].median():.0f} ms, max {d.solve_ms.max():.0f} ms")]
    counts = ", ".join(f"{OK_NAMES[k]}: {int((d.ok == k).sum())}" for k in (0, 2, 3, 5) if (d.ok == k).any())
    rows.append(("Monitors", counts or "never held or paused"))
    rows.append(("Box vs reference", f"max {err.max():.1f} cm, end {err[-1]:.1f} cm"))
    b = d[["x0", "x1", "x3", "x4"]].to_numpy()
    rows.append(("Bases moved (start to end)", f"A {100 * np.linalg.norm(b[-1, :2] - b[0, :2]):.0f} cm, "
                                               f"B {100 * np.linalg.norm(b[-1, 2:] - b[0, 2:]):.0f} cm"))
    if "tape_f_1L" in d:
        tape = d[[f"tape_f_{h}" for h in HANDS]].to_numpy()
        broken = int(d[[f"tape_broken_{h}" for h in HANDS]].to_numpy().max())
        rows.append(("Tape force (sim)", f"median {np.median(tape):.0f} N, max {tape.max():.0f} N"
                                         f"{' - TORN' if broken else ' (tears at 30 N)'}"))
    hmin = d[[f"h{j}" for j in range(69)]].to_numpy().min()
    rows.append(("Smallest barrier", f"{hmin:+.3f} ({'OK: all >= 0' if hmin >= 0 else 'NEGATIVE: a safety margin was violated'})"))
    return rows


def top_view(d: pd.DataFrame) -> go.Figure:
    f = go.Figure()
    f.add_trace(go.Scatter(x=d.ref0, y=d.ref1, name="box reference", line=dict(color=COLORS["ref"], dash="dash")))
    f.add_trace(go.Scatter(x=d.x54, y=d.x55, name="box", line=dict(color=COLORS["box"], width=3)))
    for r, (xc, yc, yawc) in (("A", ("x0", "x1", "x2")), ("B", ("x3", "x4", "x5"))):
        f.add_trace(go.Scatter(x=d[xc], y=d[yc], name=f"robot {r} base", line=dict(color=COLORS[r])))
        for i in (0, len(d) - 1):                    # heading arrows at the start and the end
            x, y, yaw = d[xc].iloc[i], d[yc].iloc[i], d[yawc].iloc[i]
            f.add_annotation(x=x + 0.15 * np.cos(yaw), y=y + 0.15 * np.sin(yaw), ax=x, ay=y, xref="x", yref="y",
                             axref="x", ayref="y", showarrow=True, arrowhead=2, arrowcolor=COLORS[r])
    f.update_layout(title="Top view (world / mocap frame): paths, and headings at start and end",
                    xaxis_title="x [m]", yaxis_title="y [m]", height=550)
    f.update_yaxes(scaleanchor="x", scaleratio=1)
    return f


def box_figure(d: pd.DataFrame) -> go.Figure:
    f = make_subplots(rows=2, cols=2, subplot_titles=("Box position vs reference", "Box position error",
                                                      "Box heading (yaw) vs reference", "Box height"))
    for i, a in enumerate("xy"):
        f.add_trace(go.Scatter(x=d.tr, y=d[f"x{54 + i}"], name=f"box {a}", line=dict(color=["#2ca02c", "#9467bd"][i])), 1, 1)
        f.add_trace(go.Scatter(x=d.tr, y=d[f"ref{i}"], name=f"ref {a}", line=dict(dash="dash", color=["#2ca02c", "#9467bd"][i])), 1, 1)
    err = d[["x54", "x55", "x56"]].to_numpy() - d[["ref0", "ref1", "ref2"]].to_numpy()
    for i, a in enumerate("xyz"):
        f.add_trace(go.Scatter(x=d.tr, y=100 * err[:, i], name=f"error {a} [cm]"), 1, 2)
    f.add_trace(go.Scatter(x=d.tr, y=100 * np.linalg.norm(err, axis=1), name="|error| [cm]", line=dict(color="black")), 1, 2)
    yaw = np.degrees(np.unwrap(np.arctan2(d.x58, d.x57)))           # R(1,0), R(0,0) (column-major)
    yref = np.degrees(np.unwrap(np.arctan2(d.ref4, d.ref3)))
    f.add_trace(go.Scatter(x=d.tr, y=yaw, name="box yaw [deg]", line=dict(color="#2ca02c")), 2, 1)
    f.add_trace(go.Scatter(x=d.tr, y=yref, name="ref yaw [deg]", line=dict(dash="dash", color="#2ca02c")), 2, 1)
    f.add_trace(go.Scatter(x=d.tr, y=d.x56, name="box (palm plane) z [m]"), 2, 2)
    f.add_trace(go.Scatter(x=d.tr, y=d.ref2, name="ref z [m]", line=dict(dash="dash")), 2, 2)
    f.update_xaxes(title_text="t [s]")
    f.update_layout(height=650, title="Payload")
    return f


def walking_figure(d: pd.DataFrame) -> go.Figure:
    f = make_subplots(rows=3, cols=2, shared_xaxes=True, subplot_titles=(
        "Robot A: vx (forward) [m/s]", "Robot B: vx (forward) [m/s]", "Robot A: vy (to its left) [m/s]",
        "Robot B: vy (to its left) [m/s]", "Robot A: wz (turn left) [rad/s]", "Robot B: wz (turn left) [rad/s]"))
    for c, (r, off) in enumerate((("A", 0), ("B", 15))):
        for j, k in enumerate(("x", "y", "z")):
            f.add_trace(go.Scatter(x=d.tr, y=d[f"u{off + j}"], name=f"{r} command", showlegend=j == 0,
                                   line=dict(color=COLORS[r])), j + 1, c + 1)
            meas = f"vmeas_{1 + c}{k}" if j < 2 else f"wmeas_{1 + c}z"
            if meas in d:
                f.add_trace(go.Scatter(x=d.tr, y=d[meas], name=f"{r} measured", showlegend=j == 0,
                                       line=dict(color=COLORS[r], dash="dot")), j + 1, c + 1)
    f.update_xaxes(title_text="t [s]", row=3)
    f.update_layout(height=750, title="Walking commands (body frame; the policy ignores |command| < 0.1)")
    return f


def hands_figure(d: pd.DataFrame) -> go.Figure | None:
    if "cmd_1L_x" not in d:
        return None
    f = make_subplots(rows=3, cols=4, shared_xaxes=True, subplot_titles=[
        f"{h} {a}" for a in ("x (forward)", "y (left)", "z (height)") for h in HANDS])
    for c, h in enumerate(HANDS):
        for j, a in enumerate("xyz"):
            f.add_trace(go.Scatter(x=d.tr, y=d[f"cmd_{h}_{a}"], name="command", showlegend=(c == 0 and j == 0),
                                   line=dict(color="#d62728")), j + 1, c + 1)
            if f"meas_{h}_{a}" in d:
                f.add_trace(go.Scatter(x=d.tr, y=d[f"meas_{h}_{a}"], name="measured (FK)", showlegend=(c == 0 and j == 0),
                                       line=dict(color="black", dash="dot")), j + 1, c + 1)
    f.update_xaxes(title_text="t [s]", row=3)
    f.update_layout(height=750, title="Hands: commanded palm vs measured palm, each robot's heading frame [m] "
                                      "(1 = robot A, 2 = robot B)")
    return f


def barrier_figure(d: pd.DataFrame) -> go.Figure:
    f = go.Figure()
    for name, cols in BARRIERS.items():
        f.add_trace(go.Scatter(x=d.tr, y=d[[f"h{j}" for j in cols]].min(axis=1), name=name))
    f.add_hline(y=0, line=dict(color="red", dash="dash"), annotation_text="0 = safety margin reached")
    f.update_layout(height=450, title="Safety barriers: smallest value per type (must stay >= 0; "
                                      "1 = no obstacle in that slot)", xaxis_title="t [s]", yaxis_title="min h")
    return f


def solver_figure(d: pd.DataFrame) -> go.Figure:
    f = make_subplots(rows=3, cols=1, shared_xaxes=True,
                      subplot_titles=("Solve time [ms] (the NMPC runs every 100 ms)", "IPOPT iterations",
                                      "Step status"))
    f.add_trace(go.Scatter(x=d.tr, y=d.solve_ms, name="solve time", mode="lines+markers", marker=dict(size=3)), 1, 1)
    f.add_hline(y=100, line=dict(color="red", dash="dash"), row=1, col=1)
    f.add_trace(go.Scatter(x=d.tr, y=d.iters, name="iterations"), 2, 1)
    for k, n in OK_NAMES.items():
        m = d.ok == k
        if m.any():
            f.add_trace(go.Scatter(x=d.tr[m], y=[n] * int(m.sum()), mode="markers", name=n, marker=dict(size=5)), 3, 1)
    f.update_xaxes(title_text="t [s]", row=3)
    f.update_layout(height=650, title="Solver and monitors")
    return f


def forces_figure(d: pd.DataFrame) -> go.Figure | None:
    if "tape_f_1L" not in d:
        return None
    f = go.Figure()
    for h in HANDS:
        f.add_trace(go.Scatter(x=d.tr, y=d[f"tape_f_{h}"], name=f"tape {h}"))
    f.add_hline(y=30, line=dict(color="red", dash="dash"), annotation_text="tears at 30 N")
    f.update_layout(height=400, title="Tape force per hand (sim)", xaxis_title="t [s]", yaxis_title="[N]")
    return f


def mocap_figure(d: pd.DataFrame) -> go.Figure | None:
    cols = [c for c in ("mc_age_ms_G1_A", "mc_age_ms_G1_B", "mc_age_ms_Payload") if c in d]
    if not cols:
        return None
    f = make_subplots(rows=2, cols=1, shared_xaxes=True, subplot_titles=(
        "Age of the last accepted mocap pose [ms] (lost above 50 ms)", "Mocap poses rejected (jumps), cumulative"))
    for c in cols:
        f.add_trace(go.Scatter(x=d.tr, y=d[c], name=c.replace("mc_age_ms_", "age ")), 1, 1)
    f.add_hline(y=50, line=dict(color="red", dash="dash"), row=1, col=1)
    for c in [c for c in ("mc_rejected_G1_A", "mc_rejected_G1_B", "mc_rejected_Payload") if c in d]:
        f.add_trace(go.Scatter(x=d.tr, y=d[c], name=c.replace("mc_rejected_", "rejected ")), 2, 1)
    f.update_xaxes(title_text="t [s]", row=2)
    f.update_layout(height=550, title="Motion capture health")
    return f


def main() -> None:
    p = argparse.ArgumentParser(description="HTML report of a cooperative-NMPC run (g1_coop_nmpc log).")
    p.add_argument("csv_file", type=Path)
    p.add_argument("--output-dir", type=Path, default=Path("logs/coop_nmpc_reports"))
    a = p.parse_args()
    d = load(a.csv_file)
    name = a.csv_file.stem
    figs = [top_view(d), box_figure(d), walking_figure(d), hands_figure(d), barrier_figure(d),
            solver_figure(d), forces_figure(d), mocap_figure(d)]
    rows = "".join(f"<tr><td><b>{k}</b></td><td>{v}</td></tr>" for k, v in summary(d, name))
    html = ["<!DOCTYPE html><html><head><meta charset='utf-8'>",
            f"<title>Coop NMPC: {name}</title>",
            "<style>body{font-family:sans-serif;margin:20px} td{padding:3px 12px;border-bottom:1px solid #ddd}</style>",
            "</head><body>", f"<h1>Cooperative NMPC run: {name}</h1>",
            f"<p><b>CSV:</b> {a.csv_file.resolve()}</p>", f"<table>{rows}</table>",
            "<p><b>Shadow runs:</b> the robots hold, so for a moving scenario only the first ~1 s of commands is "
            "representative; afterwards the NMPC chases a box that does not move and the commands grow.</p>"]
    first = True
    for fig in [f for f in figs if f is not None]:
        html.append(fig.to_html(full_html=False, include_plotlyjs=first))
        first = False
    html.append("</body></html>")
    a.output_dir.mkdir(parents=True, exist_ok=True)
    out = a.output_dir / f"{name}_report.html"
    out.write_text("\n".join(html), encoding="utf-8")
    print(f"[INFO] Saved report: {out.resolve()}")


if __name__ == "__main__":
    main()
