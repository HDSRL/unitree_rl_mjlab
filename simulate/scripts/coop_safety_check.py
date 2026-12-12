#!/usr/bin/env python3
"""Check one safety-test run (coop_safety_tests.sh) from what the robots actually received and did.

    simulate/scripts/coop_safety_check.py OUT_DIR START_EPOCH EXPECT [HOLD_CM]

OUT_DIR      the run's program output (coordinator.log, g1_ctrl_a.log, g1_ctrl_b.log)
START_EPOCH  when the case started: the g1_ctrl CSV logs written after it are this run's
EXPECT       text the coordinator must have printed (e.g. "NO START"); "-" for none
HOLD_CM      how far a hand target may move from where it was when CoopNMPC started [cm]
             (default 5: holding / small NMPC motions)

Checks (each robot, every logged policy step, 50 Hz):
  no safety stop, no Passive          g1_ctrl logs
  no "BUG" from the coordinator       coordinator.log
  hand goal and target rotations: finite unit quaternions
  hand target never jumps (> 1.5 cm in one 20 ms step: the glide limit is 1 cm)
  hand target stays within HOLD_CM of its pose at the start of CoopNMPC, also after leaving
  CoopNMPC (the box is still attached in these tests)
Prints PASS / FAIL lines; exit code 1 on any FAIL.
"""
import glob, os, sys, datetime as dt
import numpy as np, pandas as pd

out, t0, expect = sys.argv[1], float(sys.argv[2]), sys.argv[3]
hold = float(sys.argv[4]) / 100 if len(sys.argv) > 4 else 0.05
fails = []
def check(ok, what):
    print(f"  {'PASS' if ok else 'FAIL'}  {what}")
    if not ok:
        fails.append(what)

coord = open(os.path.join(out, "coordinator.log"), errors="replace").read()
ctrl = {r: open(os.path.join(out, f"g1_ctrl_{r}.log"), errors="replace").read() for r in "ab"}
check(all("SAFETY" not in ctrl[r] for r in "ab"), "no safety stop (" + ", ".join(
    l.split("] ")[-1] for r in "ab" for l in ctrl[r].splitlines() if "SAFETY" in l)[:150] + ")")
check(all("to Passive" not in ctrl[r] for r in "ab"), "no robot went to Passive")
check("BUG" not in coord, "no invalid command from the coordinator")
if expect != "-":
    check(expect in coord or any(expect in ctrl[r] for r in "ab"), f'expected: "{expect}"')

logdir = os.path.join(os.path.dirname(__file__), "..", "..", "deploy", "robots", "g1", "log", "deployment")
# this run's logs: started after the case started and before its run ended (run.txt written last)
run_txt = os.path.join(out, "run.txt")
t1 = os.path.getmtime(run_txt) if os.path.exists(run_txt) else float("inf")
for r in "ab":
    files = []
    for f in sorted(glob.glob(os.path.join(logdir, f"*_2*_{r}.csv"))):
        name = os.path.basename(f)
        try:
            start = dt.datetime.strptime(name.split("_", 1)[1][:19], "%Y-%m-%d_%H-%M-%S").timestamp()
        except ValueError:
            continue
        if t0 - 1 <= start <= t1:
            files.append((start, name.split("_")[0], f))
    if not files:
        check(False, f"robot {r}: no g1_ctrl log of this run")
        continue
    steps, worst_q, worst_jump, ref, worst_dev = 0, 0.0, 0.0, None, 0.0
    files.sort()                                         # by start time: Velocity, CoopNMPC, Velocity...
    for start, kind, f in files:
        d = pd.read_csv(f, on_bad_lines="skip")
        d = d[d[d.columns[-1]].notna()]                 # drop a line cut short by the stop (incomplete)
        need = [f"hand_{w}_quat_{s}{c}" for w in ("goal", "target") for s in "LR" for c in "wxyz"]
        if not all(c in d.columns for c in need):
            continue
        for w in ("goal", "target"):
            for s in "LR":
                q = d[[f"hand_{w}_quat_{s}{c}" for c in "wxyz"]].to_numpy(float)
                n = np.linalg.norm(q, axis=1)
                dev = np.where(np.isfinite(n), np.abs(n - 1), 99.0)   # not finite: as bad as it gets
                if len(dev):
                    worst_q = max(worst_q, float(dev.max()))
        p = d[[f"hand_target_{s}{a}" for s in "LR" for a in "xyz"]].to_numpy(float)
        if len(p) > 1:
            jump = np.linalg.norm((p[1:] - p[:-1]).reshape(-1, 2, 3), axis=2)
            worst_jump = max(worst_jump, float(np.nanmax(jump)))
        if kind == "coop" and ref is None and len(p):
            ref = p[0]                                   # the hands when CoopNMPC started; before: the
                                                         # operator's own moves (d-pad up), not checked
        if ref is not None and len(p):
            worst_dev = max(worst_dev, float(np.nanmax(np.linalg.norm((p - ref).reshape(-1, 2, 3), axis=2))))
        steps += len(d)
    kinds = "+".join(k for _, k, _ in files)
    check(worst_q < 0.05, f"robot {r}: hand rotations are unit quaternions (worst |q|-1 = {worst_q:.3f}; {steps} steps, logs {kinds})")
    check(worst_jump < 0.015, f"robot {r}: hand target never jumps (largest step {100 * worst_jump:.2f} cm)")
    if ref is not None:
        check(worst_dev < hold, f"robot {r}: hands stay within {100 * hold:.0f} cm of the start of CoopNMPC (largest {100 * worst_dev:.1f} cm)")
print("RESULT:", "PASS" if not fails else f"FAIL ({len(fails)})")
sys.exit(1 if fails else 0)
