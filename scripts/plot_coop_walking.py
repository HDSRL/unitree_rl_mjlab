"""Walking diagnostics of one cooperative-NMPC run: one HTML page that lines up the coordinator log
(10 Hz) with both robots' g1_ctrl logs (50 Hz), to see why a walk went wrong.

    python3 scripts/plot_coop_walking.py deploy/robots/g1/log/coop_nmpc/<run>.csv [--from 60]
        [--terminal-dir deploy/robots/g1/log/terminal]
    -> logs/coop_nmpc_reports/<run>_walking_diagnostics.html

Panels (time since RUN): 1 the box and the robot bases along the walk vs the reference (the box ahead
of the bases = the arms reaching); 2 sideways walking command vs achieved base speed; 3 heading change,
mocap vs IMU (a real turn shows in both, a mocap glitch only in one); 4 turn command vs gyro (dead zone
+-0.1); 5 hand workspace barriers (must stay >= 0); 6 arm shake per robot; 7 hand command chatter;
8 mocap poses rejected. The robot logs are found through the g1_ctrl terminal logs: the one whose
"CoopNMPC: phase RUN" is at the coordinator log's start time, and its "data log: coop_..." line before
it (robot log time 0 = entering CoopNMPC). Sim runs: point --terminal-dir at the test's --out folder.
Same style as scripts/plot_coop_nmpc.py (the run report).
"""
from __future__ import annotations

import argparse
import datetime as dt
import re
from pathlib import Path

import numpy as np
import pandas as pd
import plotly.graph_objects as go
from plotly.subplots import make_subplots

ROOT = Path(__file__).resolve().parents[1]
G1_LOG = ROOT / "deploy/robots/g1/log"
OUT = ROOT / "logs/coop_nmpc_reports"
COLORS = {"A": "#1f77b4", "B": "#ff7f0e", "box": "#2ca02c", "ref": "#8c8c8c", "zero": "#d62728"}
ARMS = range(13, 27)                               # arm joints in the g1_ctrl log (27-dof order)
STAMP = re.compile(r"^\[(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\.\d+)\]")


def stamp(line: str) -> dt.datetime | None:
    m = STAMP.match(line)
    return dt.datetime.strptime(m.group(1), "%Y-%m-%d %H:%M:%S.%f") if m else None


def find_robot_log(run_start: dt.datetime, robot: str, terminal_dir: Path) -> tuple[Path, float]:
    """The robot's coop CSV of this run and the time from its start (entering CoopNMPC) to RUN [s]."""
    for f in sorted(terminal_dir.glob(f"g1_ctrl_{robot}_*.txt")) + sorted(terminal_dir.glob(f"g1_ctrl_{robot}.log")):
        csv, t_csv = None, None
        for line in f.read_text(errors="replace").splitlines():
            t = stamp(line)
            if "data log:" in line and "/coop_" in line:
                csv, t_csv = Path(line.split("data log:")[1].strip()), t
            elif "CoopNMPC: phase RUN" in line and csv is not None and t is not None:
                if abs((t - run_start).total_seconds()) < 3.0:
                    return csv, (t - t_csv).total_seconds()
    raise SystemExit(f"no g1_ctrl_{robot} terminal log in {terminal_dir} with a RUN at {run_start:%H:%M:%S}")


def heading_from_quat(r: pd.DataFrame) -> np.ndarray:
    w, x, y, z = (r[f"imu_quat_{k}"].to_numpy() for k in "wxyz")
    return np.degrees(np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", type=Path, help="coordinator log (deploy/robots/g1/log/coop_nmpc/<run>.csv)")
    ap.add_argument("--from", dest="t_from", type=float, default=0.0, help="start of the plot [s since RUN]")
    ap.add_argument("--terminal-dir", type=Path, default=G1_LOG / "terminal", help="g1_ctrl terminal logs")
    a = ap.parse_args()

    # The coordinator log is named after RUN's start: <scenario>_<YYYY-MM-DD_HH-MM-SS>.csv
    m = re.search(r"(\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d)", a.csv.name)
    run_start = dt.datetime.strptime(m.group(1), "%Y-%m-%d_%H-%M-%S")
    d = pd.read_csv(a.csv)
    d = d[d.ok != -1].copy()                       # the final row holds only the last state
    d["tr"] = d.t - d.t.iloc[0]
    robots = {}
    for r in ("a", "b"):
        path, t0 = find_robot_log(run_start, r, a.terminal_dir)
        log = pd.read_csv(path)
        log["tr"] = log.timestep - t0              # time since RUN, like the coordinator log
        robots[r.upper()] = log
        print(f"robot {r.upper()}: {path.name}, RUN {t0:.3f} s into it")

    m = (d.tr >= a.t_from).to_numpy()
    t = d.tr[m]
    R0 = d[[f"ref{3 + i}" for i in range(9)]].to_numpy()[0].reshape(3, 3).T   # column-major in the log
    walk_dir = R0[:2, 1]                            # box y at the start (the sideways direction)

    def along(xy: np.ndarray) -> np.ndarray:        # [cm] along the walk, from the first sample
        return 100 * ((xy - xy[0]) @ walk_dir)

    f = make_subplots(rows=8, cols=1, shared_xaxes=True, vertical_spacing=0.025, subplot_titles=(
        "1. Along the walk [cm]: reference, box, robot bases (box ahead of the bases = arms reaching)",
        "2. Sideways walking: commanded (NMPC, cap 0.30) vs achieved base speed [m/s] (robot frame, + = robot's left)",
        f"3. Heading change since t = {a.t_from:g} s [deg]: mocap (solid) vs IMU (dotted)",
        "4. Turn command (dotted) vs measured turn rate (gyro, solid) [rad/s]: dead zone +-0.1 shaded",
        "5. Hand workspace barrier per hand (must stay >= 0): h52-53 robot A, h54-55 robot B",
        "6. Arm shake per robot [rad/s]: arm joint speed minus its 0.1 s average, RMS over 1 s",
        "7. Hand command chatter [cm]: largest step-to-step change of a robot's palm commands",
        "8. Mocap: poses rejected by the jump filter (cumulative)"))
    f.add_trace(go.Scatter(x=t, y=along(d[["ref0", "ref1"]].to_numpy()[m]), name="reference",
                           line=dict(color=COLORS["ref"], dash="dash")), 1, 1)
    f.add_trace(go.Scatter(x=t, y=along(d[["x54", "x55"]].to_numpy()[m]), name="box",
                           line=dict(color=COLORS["box"], width=2.5)), 1, 1)
    for name, (vy, yaw_c, x, y), hand_cols, h_cols in (("A", ("u1", "x2", "x0", "x1"), ("1L", "1R"), (52, 53)),
                                                       ("B", ("u16", "x5", "x3", "x4"), ("2L", "2R"), (54, 55))):
        c, r = COLORS[name], robots[name]
        p = d[[x, y]].to_numpy()
        f.add_trace(go.Scatter(x=t, y=along(p[m]), name=f"base {name}", line=dict(color=c)), 1, 1)
        # 2. achieved sideways speed: mocap base velocity in the robot's heading frame, 0.5 s average
        v = np.gradient(p, d.tr.to_numpy(), axis=0)
        yaw = d[yaw_c].to_numpy()
        v_side = pd.Series(-np.sin(yaw) * v[:, 0] + np.cos(yaw) * v[:, 1]).rolling(5, center=True, min_periods=1).mean()
        f.add_trace(go.Scatter(x=t, y=d[vy][m], name=f"vy command {name}", line=dict(color=c, dash="dot")), 2, 1)
        f.add_trace(go.Scatter(x=t, y=v_side[m], name=f"vy achieved {name}", line=dict(color=c)), 2, 1)
        # 3. heading change, mocap (coordinator state) vs IMU (robot log, interpolated to 10 Hz)
        h_mocap = np.degrees(np.unwrap(yaw))
        h_imu = np.interp(d.tr.to_numpy(), r.tr.to_numpy(), heading_from_quat(r))
        f.add_trace(go.Scatter(x=t, y=h_mocap[m] - h_mocap[m][0], name=f"heading {name} mocap", line=dict(color=c)), 3, 1)
        f.add_trace(go.Scatter(x=t, y=h_imu[m] - h_imu[m][0], name=f"heading {name} IMU", line=dict(color=c, dash="dot")), 3, 1)
        # 4. turn command vs gyro (robot log, 50 Hz)
        rm = (r.tr >= a.t_from).to_numpy() & (r.tr <= d.tr.iloc[-1]).to_numpy()
        f.add_trace(go.Scatter(x=r.tr[rm], y=r.command_yaw_rate[rm], name=f"wz command {name}",
                               line=dict(color=c, dash="dot")), 4, 1)
        f.add_trace(go.Scatter(x=r.tr[rm], y=r.root_com_ang_vel_b_z[rm].rolling(10, center=True, min_periods=1).mean(),
                               name=f"gyro z {name} (0.2 s avg)", line=dict(color=c)), 4, 1)
        # 5. workspace barriers of this robot's hands
        for j, dash in zip(h_cols, ("solid", "dot")):
            f.add_trace(go.Scatter(x=t, y=d[f"h{j}"][m], name=f"h{j} ({name} {'L' if j % 2 == 0 else 'R'})",
                                   line=dict(color=c, dash=dash)), 5, 1)
        # 6. arm shake: joint speed minus a 5-sample (0.1 s) moving average, RMS over 50 samples (1 s)
        q = r[[f"joint_vel_{j}" for j in ARMS]].to_numpy()
        hf = q - pd.DataFrame(q).rolling(5, center=True, min_periods=1).mean().to_numpy()
        shake = np.sqrt(pd.Series((hf ** 2).mean(axis=1)).rolling(50, center=True, min_periods=1).mean())
        f.add_trace(go.Scatter(x=r.tr[rm], y=shake[rm], name=f"arm shake {name}", line=dict(color=c)), 6, 1)
        # 7. command chatter
        cmd = np.hstack([d[[f"cmd_{h}_{k}" for k in "xyz"]].to_numpy() for h in hand_cols])
        step = 100 * np.r_[0.0, np.abs(np.diff(cmd, axis=0)).max(axis=1)]
        f.add_trace(go.Scatter(x=t, y=step[m], name=f"command step {name}", line=dict(color=c)), 7, 1)
        # 8. mocap
        f.add_trace(go.Scatter(x=t, y=d[f"mc_rejected_G1_{name}"][m], name=f"rejected G1_{name}", line=dict(color=c)), 8, 1)
    f.add_trace(go.Scatter(x=t, y=d.mc_rejected_Payload[m], name="rejected Payload", line=dict(color=COLORS["box"])), 8, 1)
    f.add_hrect(y0=-0.1, y1=0.1, fillcolor="#eeeeee", line_width=0, layer="below", row=4, col=1)
    f.add_hline(y=0, line=dict(color=COLORS["zero"], dash="dash"), row=5, col=1)
    f.update_xaxes(title_text="t since RUN [s]", row=8, col=1)
    f.update_layout(height=2300, template="plotly_white", legend=dict(font=dict(size=10)),
                    title=f"Walking diagnostics: {a.csv.stem}")
    OUT.mkdir(parents=True, exist_ok=True)
    out = OUT / f"{a.csv.stem}_walking_diagnostics.html"
    f.write_html(out, include_plotlyjs="cdn")
    print(f"[INFO] Saved: {out}")


if __name__ == "__main__":
    main()
