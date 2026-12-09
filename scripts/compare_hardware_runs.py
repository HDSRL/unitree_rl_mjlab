"""Compare G1 hands-policy deployment logs: hardware vs sim, hand tracking per preset, margins.

Two commands (run from the repo root, like plot_deployment.py):

  python scripts/compare_hardware_runs.py list [--since 2026-11-25]
      Every log in deploy/robots/g1/log/deployment with duration, hardware or sim, walking share.

  python scripts/compare_hardware_runs.py compare 2026-11-27_13-51-36 2026-12-08_19-47-01 [--labels A B]
      Hand tracking per preset (standing / walking), arm torques, arm shake, and safety margins.
      A log can be given as a path or as its timestamp.

How the numbers are made (see doc/hardware_log.md):
- Hardware or sim: the robot reports tau_est in 0.0625 Nm steps; MuJoCo's is continuous.
- Palm pose: forward kinematics of the logged joints + IMU roll/pitch on the training model
  (plot_deployment.actual_palm_positions), so it is the model's palm site: the point the
  policy tracks, not the real hand.
- Hold phase only: the glided hand target has reached the preset goal for at least 0.5 s.
- Presets are matched across logs by their left-hand goal position (within 2 mm).
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import yaml

# Same folder as this script, so plain imports work when run as scripts/compare_hardware_runs.py.
from plot_deployment import HAND_AXES, actual_palm_positions, joint_columns, orientation_error_deg

LOG_DIR = Path("deploy/robots/g1/log/deployment")
CONFIG = Path("deploy/robots/g1/config/config.yaml")
LOG_DT = 0.02                    # one row per policy step (50 Hz)
HOLD_ROWS = 25                   # 0.5 s settled before a row counts as "holding"
MIN_ROWS = 50                    # skip preset/mode groups with less than 1 s of data
JOINT_COUNT = 27

# Hand presets used so far (left-hand goal position, heading frame [m]). Unknown goals get
# a name from their position.
KNOWN_PRESETS = {
    "down": (0.029, 0.229, 0.660),
    "wide-high": (0.101, 0.401, 0.892),
    "forward": (0.265, 0.218, 0.849),
    "fwd-narrow": (0.299, 0.145, 0.895),
    "high": (0.188, 0.241, 0.974),
    "cradle": (0.280, 0.130, 0.860),
}

# Arm joints in the 27-DoF log order: legs 0-11, waist yaw 12, left arm 13-19, right arm 20-26.
ARM_JOINTS = ["sh_pitch", "sh_roll", "sh_yaw", "elbow", "wr_roll", "wr_pitch", "wr_yaw"]
LEFT_ARM, RIGHT_ARM = 13, 20
# The log has no waist roll/pitch; the safety config lists all 29 SDK motors.
LOG_TO_SDK = [i for i in range(29) if i not in (13, 14)]


def resolve_log(name: str) -> Path:
    """Accept a path or a timestamp like 2026-12-08_19-47-01."""
    path = Path(name)
    if path.exists():
        return path
    return LOG_DIR / f"velocity_{name}.csv"


def load_log(path: Path) -> pd.DataFrame:
    """Read a log, tolerating broken rows (e.g. two controllers writing at once)."""
    data = pd.read_csv(path, low_memory=False, on_bad_lines="skip")
    data = data.apply(pd.to_numeric, errors="coerce")       # broken cells -> NaN
    return data.dropna(subset=["timestep", "joint_pos_0", f"joint_tau_est_{JOINT_COUNT - 1}"])


def hardware_fraction(data: pd.DataFrame) -> float:
    """Share of non-small tau_est values on the robot's 0.0625 Nm grid (~0.4 robot, ~0 sim)."""
    tau = data[joint_columns("joint_tau_est", JOINT_COUNT)].to_numpy().ravel()
    tau = tau[np.abs(tau) > 0.2]
    if len(tau) == 0:
        return float("nan")
    steps = tau / 0.0625
    return float(np.mean(np.abs(steps - np.round(steps)) < 1e-3))


def walking_mask(data: pd.DataFrame) -> np.ndarray:
    """Rows with a real walking command (the policy's command dead zone is ~0.1)."""
    speed = np.hypot(data["command_vx"], data["command_vy"])
    return ((speed > 0.15) | (data["command_yaw_rate"].abs() > 0.15)).to_numpy()


def preset_name(goal_left: np.ndarray) -> str:
    for name, position in KNOWN_PRESETS.items():
        if np.all(np.abs(goal_left - position) < 2e-3):
            return name
    return "L({:.2f},{:.2f},{:.2f})".format(*goal_left)


def list_logs(since: str) -> None:
    print(f"{'log':36s} {'dur s':>6s} {'source':>8s} {'q-grid':>6s} {'hands':>5s} {'walk %':>6s}")
    for path in sorted(LOG_DIR.glob("velocity_*.csv")):
        if path.stem.removeprefix("velocity_") < since:
            continue
        data = load_log(path)
        if len(data) < MIN_ROWS:
            continue
        grid = hardware_fraction(data)
        source = "HARDWARE" if grid > 0.2 else "sim"
        hands = bool(data["hand_target_Lx"].notna().mean() > 0.5) if "hand_target_Lx" in data else False
        duration = data["timestep"].iloc[-1] - data["timestep"].iloc[0]
        print(f"{path.name:36s} {duration:6.1f} {source:>8s} {grid:6.2f} {str(hands):>5s} "
              f"{100 * walking_mask(data).mean():6.1f}")


def preset_table(label: str, data: pd.DataFrame) -> list[dict]:
    """One row per (preset, standing/walking) hold: tracking, torques, shake."""
    palm_pos, palm_rot, tilt_deg = actual_palm_positions(data, JOINT_COUNT)
    rot_error = orientation_error_deg(data, palm_rot)
    target = data[[f"hand_target_{a}" for a in HAND_AXES]].to_numpy()
    goal = data[[f"hand_goal_{a}" for a in HAND_AXES]].to_numpy()
    error = palm_pos - target                                # actual - target [m], (N, 6)

    reached = np.all(np.abs(target - goal) < 1e-3, axis=1)
    # rolling(...).min() == 1 only if every row in the last 0.5 s had reached the goal.
    holding = pd.Series(reached).rolling(HOLD_ROWS).min().fillna(0).to_numpy().astype(bool)
    walking = walking_mask(data)

    dq = data[joint_columns("joint_vel", JOINT_COUNT)].to_numpy()
    tau = data[joint_columns("joint_tau_est", JOINT_COUNT)].to_numpy()
    q_target = data[joint_columns("target_joint_pos", JOINT_COUNT)].to_numpy()
    arms = list(range(LEFT_ARM, LEFT_ARM + 14))
    # Arm shake: joint velocity minus its 5-sample moving average = roughly the 10-25 Hz band.
    smooth = pd.DataFrame(dq[:, arms]).rolling(5, center=True).mean().to_numpy()
    shake = dq[:, arms] - smooth
    # Largest arm target change per policy step [deg].
    target_step = np.degrees(np.abs(np.diff(q_target[:, arms], axis=0, prepend=q_target[:1, arms]))).max(axis=1)

    rows = []
    goal_keys = np.round(goal[:, :3], 3)
    for key in np.unique(goal_keys[holding], axis=0):
        at_preset = np.all(goal_keys == key, axis=1)
        for mode, mode_mask in (("stand", ~walking), ("walk", walking)):
            sel = holding & at_preset & mode_mask
            if sel.sum() < MIN_ROWS:
                continue
            e = error[sel]
            err_cm = 100 * np.stack([np.linalg.norm(e[:, :3], axis=1), np.linalg.norm(e[:, 3:], axis=1)], axis=1)
            row = dict(
                run=label, preset=preset_name(key), mode=mode, sec=sel.sum() * LOG_DT,
                err_L=np.median(err_cm[:, 0]), err_R=np.median(err_cm[:, 1]), err_p90=np.percentile(err_cm, 90),
                # Signed error, both hands averaged; right-hand y mirrored so +y = outward.
                dx=100 * (e[:, 0] + e[:, 3]).mean() / 2,
                dy=100 * (e[:, 1] - e[:, 4]).mean() / 2,
                dz=100 * (e[:, 2] + e[:, 5]).mean() / 2,
                rot_L=np.nanmedian(rot_error[sel, 0]) if np.isfinite(rot_error[sel, 0]).any() else np.nan,
                rot_R=np.nanmedian(rot_error[sel, 1]) if np.isfinite(rot_error[sel, 1]).any() else np.nan,
                shake=np.sqrt(np.nanmean(shake[sel] ** 2)),
                step_deg=np.median(target_step[sel]),
                tilt_p95=np.percentile(tilt_deg[sel], 95),
            )
            for k, joint in enumerate(ARM_JOINTS):           # mean |tau|, both arms averaged [Nm]
                row[f"tau_{joint}"] = (np.abs(tau[sel, LEFT_ARM + k]).mean() + np.abs(tau[sel, RIGHT_ARM + k]).mean()) / 2
            rows.append(row)
    return rows


def margins(label: str, data: pd.DataFrame) -> list[str]:
    """Largest use of each arm joint's trip limits over the whole log (1.0 = trips)."""
    safety = yaml.safe_load(CONFIG.read_text())["FSM"]["Velocity"]["safety"]
    q_min = np.array(safety["q_min"])[LOG_TO_SDK]
    q_max = np.array(safety["q_max"])[LOG_TO_SDK]
    tau_max = np.array(safety["tau_max"])[LOG_TO_SDK]
    dq_max = np.array(safety["dq_max"])[LOG_TO_SDK]
    q = data[joint_columns("joint_pos", JOINT_COUNT)].to_numpy()
    dq = data[joint_columns("joint_vel", JOINT_COUNT)].to_numpy()
    tau = data[joint_columns("joint_tau_est", JOINT_COUNT)].to_numpy()
    q_use = np.abs(q - (q_min + q_max) / 2) / ((q_max - q_min) / 2)
    # Sustained torque (0.1 s mean), as the deploy's torque trip only reacts to sustained torque.
    tau_use = pd.DataFrame(np.abs(tau)).rolling(5).mean().to_numpy() / tau_max
    dq_use = np.abs(dq) / dq_max
    lines = [f"{label}: largest use of the trip limits (L / R)"]
    for k, joint in enumerate(ARM_JOINTS):
        a, b = LEFT_ARM + k, RIGHT_ARM + k
        lines.append(f"  {joint:9s} position {q_use[:, a].max():.2f} / {q_use[:, b].max():.2f}   "
                     f"torque {np.nanmax(tau_use[:, a]):.2f} / {np.nanmax(tau_use[:, b]):.2f}   "
                     f"speed {dq_use[:, a].max():.2f} / {dq_use[:, b].max():.2f}")
    legs = q_use[:, :12].max(axis=0)
    lines.append(f"  legs: worst position {legs.max():.2f} (joint {legs.argmax()})")
    return lines


def compare(logs: list[str], labels: list[str] | None) -> None:
    labels = labels or [Path(name).stem.removeprefix("velocity_") for name in logs]
    rows, margin_lines = [], []
    for name, label in zip(logs, labels):
        data = load_log(resolve_log(name))
        grid = hardware_fraction(data)
        print(f"{label}: {'HARDWARE' if grid > 0.2 else 'sim'} (q-grid {grid:.2f}), "
              f"{data['timestep'].iloc[-1] - data['timestep'].iloc[0]:.0f} s")
        rows += preset_table(label, data)
        margin_lines += margins(label, data)

    table = pd.DataFrame(rows).sort_values(["preset", "mode", "run"])
    pd.set_option("display.width", 250, "display.max_columns", 40, "display.precision", 2)
    tracking = ["preset", "mode", "run", "sec", "err_L", "err_R", "err_p90", "dx", "dy", "dz",
                "rot_L", "rot_R", "shake", "step_deg", "tilt_p95"]
    print("\nHand tracking during holds: error [cm] median per hand, p90 of both; dx/dy/dz signed mean [cm] "
          "(+y outward); rot [deg]; shake = 10-25 Hz arm joint speed RMS [rad/s]; step = arm target change "
          "per step [deg]; tilt [deg]")
    print(table[tracking].to_string(index=False))
    print("\nArm torque during holds, mean |tau| of both arms [Nm]")
    print(table[["preset", "mode", "run"] + [f"tau_{j}" for j in ARM_JOINTS]].to_string(index=False))
    print()
    print("\n".join(margin_lines))


def main() -> None:
    parser = argparse.ArgumentParser(description="Compare G1 hands-policy deployment logs.")
    commands = parser.add_subparsers(dest="command", required=True)
    list_cmd = commands.add_parser("list", help="list logs: hardware or sim, duration, walking share")
    list_cmd.add_argument("--since", default="", help="only logs from this timestamp on, e.g. 2026-11-25")
    compare_cmd = commands.add_parser("compare", help="per-preset tracking and margins for some logs")
    compare_cmd.add_argument("logs", nargs="+", help="log paths or timestamps")
    compare_cmd.add_argument("--labels", nargs="+", help="names for the logs in the tables")
    args = parser.parse_args()

    if args.command == "list":
        list_logs(args.since)
    else:
        if args.labels and len(args.labels) != len(args.logs):
            parser.error("give one label per log")
        compare(args.logs, args.labels)


if __name__ == "__main__":
    main()
