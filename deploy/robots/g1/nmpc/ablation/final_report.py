#!/usr/bin/env python3
"""Final random-forest comparison (advisor's plan, 2026-12-22): tables, failure reasons, logs.

    python3 deploy/robots/g1/nmpc/ablation/final_report.py

Stage 1: ours with the turn-rate limit (|dwz| <= 0.5 rad/s per step) and theta_max = 15 / 20 deg on layouts 1-20
(tags ours_p15dwz / ours_p20dwz). Stage 2: ours (chosen theta) vs CBF-QP only with the same limits on the new layouts
21-40 (tags ours_final / qponly_final). Success = final error < 15 cm, no safety stop or hold, the run not cut short,
no real contact (true robot / box geometry vs the true pillars; the CBFs of both see the pillars 8 cm wider).
Writes doc/ablation_results/final_comparison/: README.md (tables), stage1.csv, stage2.csv, logs/ (gzip).
"""
import glob
import gzip
import os
import re
import shutil
import sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
REPO = os.path.normpath(os.path.join(HERE, "../../../../.."))
LOGS = os.path.normpath(os.path.join(HERE, "../../log/coop_nmpc"))
OUT = os.path.join(REPO, "doc/ablation_results/final_comparison")
# The CBF-QP's stage-2 tag: _final2 = the rerun after the robot-side hand-position check was raised to 1.2 m in
# simulation (in the first run, _final, it froze robots in 11 layouts; kept in stage2_first_qponly_run.csv).
QP_TAG = os.environ.get("QP_TAG", "_final2")


def row(seed, method, tag):
    os.environ["RF_TAG"] = tag
    import importlib
    import compare_random_forest as C
    importlib.reload(C)
    r = C.run_row(seed, method)
    if r is None:
        return None
    clip = f"RF_s{seed}_{method}{tag}"
    trip = ""
    for f in glob.glob(f"/tmp/coop_nmpc_{clip}/g1_ctrl_*.log"):
        for line in open(f, errors="ignore"):
            if "SAFETY:" in line:
                robot = os.path.basename(f)[len("g1_ctrl_")].upper()   # g1_ctrl_a.log -> A
                trip = "robot " + robot + ": " + line.split("SAFETY:")[1].strip().split(" -> ")[0]
                break
    mon = ""
    cl = f"/tmp/coop_nmpc_{clip}/coordinator.log"
    if os.path.exists(cl):
        lines = [ln for ln in open(cl, errors="ignore") if re.search(r"COMMAND NOT SENT|GRASP CONSTRAINTS|NO GOOD MEASUREMENT", ln)]
        stops = [ln for ln in lines if "stopped" in ln or "GRASP CONSTRAINTS" in ln]
        pick = (stops or lines)
        if pick:
            mon = re.sub(r"^\[coop\] ", "", pick[-1].strip())
            mon = re.sub(r": robots hold.*|: NMPC stopped.*", "", mon)
            if not stops:
                mon += " (held, then continued)"
    reasons = []
    if trip:
        reasons.append("joint-limit trip -> Passive (" + trip + ")")
    elif mon:
        reasons.append("monitor: " + mon)
    if r["contact"] and not trip:
        reasons.append(f"contact {r['true_clr'] * 100:.1f} cm ({r['true_part']})")
    if not trip and not r["stopped"] and r["final"] >= 0.15:
        reasons.append(f"did not reach the goal ({r['final']:.1f} m short)")
    # commands the robots rejected (State_RLBase: "invalid command from the coordinator"): a frozen robot
    r["invalid_cmds"] = sum(open(f, errors="ignore").read().count("invalid command from the coordinator")
                            for f in glob.glob(f"/tmp/coop_nmpc_{clip}/g1_ctrl_*.log"))
    if r["invalid_cmds"] > 0:
        reasons.append(f"robot froze: {r['invalid_cmds']} rejected commands")
    r["reason"] = "success" if r["success"] else "; ".join(reasons) or "?"
    r["tag"] = tag
    return r


def md_table(d, cols, names):
    s = "| " + " | ".join(names) + " |\n|" + "---|" * len(cols) + "\n"
    for _, x in d.iterrows():
        cells = []
        for c in cols:
            v = x[c]
            cells.append(f"{v:.3f}" if isinstance(v, float) else str(v))
        s += "| " + " | ".join(cells) + " |\n"
    return s


def main():
    os.makedirs(os.path.join(OUT, "logs"), exist_ok=True)
    st1 = pd.DataFrame([r for th in (15, 20) for s in range(1, 21) if (r := row(s, "ours", f"_p{th}dwz")) is not None])
    st2 = pd.DataFrame([r for s in range(21, 41) for meth in ("ours", "qponly")
                        if (r := row(s, meth, "_final" if meth == "ours" else QP_TAG)) is not None])
    st1.to_csv(os.path.join(OUT, "stage1.csv"), index=False)
    st2.to_csv(os.path.join(OUT, "stage2.csv"), index=False)
    th = open(os.path.join(HERE, "../../log/coop_ablation/random_forest/final_theta.txt")).read().split()[-1] \
        if os.path.exists(os.path.join(HERE, "../../log/coop_ablation/random_forest/final_theta.txt")) else "?"

    md = ["# Final comparison on random forests (closed loop)\n",
          "Setup: MuJoCo, two G1s on the v2.5 policy, taped 1.5 kg box, the coordinator with all safety monitors. "
          "20 random layouts of the forest's 14 pillars (same path, goal, timing). The CBFs of both methods see every "
          "pillar 8 cm wider (arms are not in the CBF model); the sim keeps the true pillars. Both methods: "
          "palm-orientation limit theta_max and the turn-rate limit |dwz| <= 0.5 rad/s per step (the command monitor "
          "allows 0.6). Success = final error < 15 cm, no safety stop or hold, the run not cut short, no real contact "
          "(true robot and box geometry vs the true pillars, MuJoCo collision detection on the saved states).\n"]
    for thd in (15, 20):
        d = st1[st1["tag"] == f"_p{thd}dwz"]
        ok = d[d["success"]]
        md.append(f"Stage 1, theta_max = {thd} deg (layouts 1-20): **{len(ok)}/{len(d)}** successes, "
                  f"mean RMS of the successes {ok['rms'].mean() * 100:.1f} cm\n")
    md.append(f"\n**Chosen: theta_max = {th} deg.**\n\n## Stage 1 (ours only, layouts 1-20)\n")
    md.append(md_table(st1.sort_values(["tag", "seed"]), ["tag", "seed", "success", "rms", "final", "true_clr", "invalid_cmds", "reason"],
                       ["setting", "layout", "success", "RMS m", "final err m", "true clearance m", "rejected cmds", "result"]))
    md.append("\n## Stage 2 (the reported result: new layouts 21-40, both methods, same limits)\n")
    p = st2.pivot(index="seed", columns="method", values=["success", "rms"]).dropna()
    so, sq = int(p[("success", "ours")].sum()), int(p[("success", "qponly")].sum())
    lower = int((p[("rms", "ours")] < p[("rms", "qponly")]).sum())
    both = p[(p[("success", "ours")] == True) & (p[("success", "qponly")] == True)]  # noqa: E712
    md.append(f"- Successes: **ours {so}/{len(p)}**, CBF-QP only {sq}/{len(p)}\n")
    md.append(f"- Commands rejected by a robot (a frozen robot), all runs in this table: "
              f"{int(st2['invalid_cmds'].sum())} (ours {int(st2[st2.method == 'ours']['invalid_cmds'].sum())}, "
              f"CBF-QP {int(st2[st2.method == 'qponly']['invalid_cmds'].sum())})\n")
    md.append(f"- CBF-QP runs: `{QP_TAG[1:] if QP_TAG.startswith('_') else QP_TAG}` = the rerun with the robot-side hand-position check "
              f"at 1.2 m in simulation (in the first CBF-QP run a 1.0 m check froze robots in 11 layouts: 22, 23, 24, 26, 28, 29, 30, "
              f"32, 33, 37, 39; that run's table is kept in stage2_first_qponly_run.csv / README_first_qponly_run.md and its robot "
              f"logs in robot_logs/qponly_final_first_run/)\n")
    md.append(f"- Payload RMS lower for ours in **{lower}/{len(p)}** layouts\n")
    if len(both):
        md.append(f"- Where both succeed ({len(both)}): ours {both[('rms', 'ours')].mean() * 100:.1f} +- "
                  f"{both[('rms', 'ours')].astype(float).std(ddof=0) * 100:.1f} cm, CBF-QP only "
                  f"{both[('rms', 'qponly')].mean() * 100:.1f} +- {both[('rms', 'qponly')].astype(float).std(ddof=0) * 100:.1f} cm\n")
    try:
        from scipy.stats import wilcoxon
        pv = wilcoxon(p[("rms", "ours")].astype(float), p[("rms", "qponly")].astype(float), alternative="less").pvalue
        md.append(f"- Wilcoxon signed-rank on the RMS of all {len(p)} layouts (ours < CBF-QP only): p = {pv:.2g}\n")
    except Exception as e:   # scipy missing or too few pairs
        md.append(f"- (Wilcoxon not computed: {e})\n")
    md.append("- Reruns (simulation infrastructure, not the controller; the newest run of each is used, the first one is "
              "kept in the logs): ours layout 25 (the simulator did not load the scene at start: no payload box, a knee "
              "joint read 0 -> Passive before anything moved) and ours layout 32 (simulated mocap lost robot A for 0.3 s, "
              "the measurement monitor stopped the run).\n")
    md.append("\nFailure reasons:\n\n")
    for meth, name in (("ours", "ours"), ("qponly", "CBF-QP only")):
        f = st2[(st2["method"] == meth) & (~st2["success"])]
        md.append(f"- {name}: " + ("; ".join(f"layout {int(x.seed)}: {x.reason}" for _, x in f.iterrows()) or "none") + "\n")
    md.append("\n" + md_table(st2.sort_values(["seed", "method"]), ["seed", "method", "tag", "success", "rms", "final", "true_clr",
                                                                    "invalid_cmds", "reason"],
                              ["layout", "method", "run", "success", "RMS m", "final err m", "true clearance m",
                               "rejected cmds", "result"]))
    md.append("\nLogs (gzip): `logs/` = every run of both stages (`sim_rforest_sN_<tag>_*.csv.gz` with `_obstacles` / "
              "`_layout`); tags ours_p15dwz / ours_p20dwz (stage 1), ours_final / qponly_final (stage 2). Layouts: "
              "`layouts_s21-40.png`. Columns: deploy/robots/g1/nmpc/include/CoopLog.hpp plus the sim extras in each header.\n")
    open(os.path.join(OUT, "README.md"), "w").write("".join(md))

    n = 0
    for tag in ("ours_p15dwz", "ours_p20dwz", "ours_final", "qponly_final", "qponly_final2"):
        for f in glob.glob(os.path.join(LOGS, f"sim_rforest_s*_{tag}_2*.csv")):
            with open(f, "rb") as src, gzip.GzipFile(os.path.join(OUT, "logs", os.path.basename(f) + ".gz"), "wb", 9, mtime=0) as dst:
                shutil.copyfileobj(src, dst)
            n += 1
    rl = os.path.join(OUT, "robot_logs", "qponly" + QP_TAG)
    os.makedirs(rl, exist_ok=True)
    for s in range(21, 41):
        for f in glob.glob(f"/tmp/coop_nmpc_RF_s{s}_qponly{QP_TAG}/*.log"):
            if os.path.basename(f) in ("g1_ctrl_a.log", "g1_ctrl_b.log", "coordinator.log", "simulator.log"):
                with open(f, "rb") as src, gzip.GzipFile(os.path.join(rl, f"s{s}_" + os.path.basename(f) + ".gz"), "wb", 9, mtime=0) as dst:
                    shutil.copyfileobj(src, dst)
    lay = os.path.join(HERE, "../../log/coop_ablation/random_forest/layouts_s21-40.png")
    if os.path.exists(lay):
        shutil.copy(lay, OUT)
    print("".join(md[:6]))
    print(f"wrote {OUT} ({n} log files)")


if __name__ == "__main__":
    main()
