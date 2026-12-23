#!/usr/bin/env python3
"""Ours vs CBF-QP only on the random forests (closed loop), paired per layout.

    python3 deploy/robots/g1/nmpc/ablation/compare_random_forest.py

For every rforest_sSEED with both runs (log tags ours / qponly) it computes the per-step metrics
(closed_loop_metrics.metrics) and prints / writes log/coop_ablation/random_forest/results.csv:
success (final error < 15 cm, no contact, no safety stop), payload RMS / max, final error, minimum clearances,
time until the error stays below 15 cm. With >= 6 paired layouts it also runs a Wilcoxon signed-rank test on the
RMS of the layouts where both succeed.
"""
import glob
import os
import re
import sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import closed_loop_metrics as M  # noqa: E402
from physical_clearance import min_clearance  # noqa: E402

REPO = os.path.normpath(os.path.join(HERE, "../../../../.."))
TAG = os.environ.get("RF_TAG", "_i")      # log tags: ours<TAG> / qponly<TAG> (inflated pillars: "_i")

LOGS = os.path.normpath(os.path.join(HERE, "../../log/coop_nmpc"))
OUT = os.path.normpath(os.path.join(HERE, "../../log/coop_ablation/random_forest"))


def run_row(seed, method):
    files = [f for f in glob.glob(os.path.join(LOGS, f"sim_rforest_s{seed}_{method}{TAG}_2*.csv"))
             if not f.endswith(("_layout.csv", "_obstacles.csv"))]
    if not files:
        return None
    m = M.metrics(max(files, key=os.path.getmtime))
    bad = np.where(m["err_pos"].values > 0.15)[0]
    settle = (m["t"].values[bad[-1] + 1] if len(bad) and bad[-1] + 1 < len(m) else np.nan) if len(bad) else 0.0
    stop = m.index[m["ok"].isin([2, 3, 5])]
    # contact = the REAL geometry (every robot / box collision geom vs the true pillars, from the saved states);
    # clr_box / clr_base above are against the inflated pillars the CBFs use
    qpos = os.path.join(REPO, "videos/ablations", f"RF_s{seed}_{method}{TAG}.qpos")
    scene = os.path.join(REPO, "src/assets/robots/unitree_g1/xmls", f"scene_two_g1_coop_rforest_s{seed}.xml")
    true_clr, _, true_pair, _ = min_clearance(scene, qpos) if os.path.exists(qpos) else (np.nan, None, None, None)
    contact = bool(true_clr < 0) or m["contact_N"].max() > 0
    final = m["err_pos"].iloc[-1]
    return dict(seed=seed, method=method, rms=float(np.sqrt(np.mean(m["err_pos"] ** 2))), max=m["err_pos"].max(),
                final=final, clr_box=m["clr_box"].min(), clr_base=m["clr_base"].min(), true_clr=true_clr,
                true_part=true_pair[0] if true_pair else "", settle_t=settle,
                stopped=len(stop) > 0, contact=bool(contact),
                passive=bool(m["t"].max() < 79.0),   # the run ended early: a robot went Passive (joint limit / torque trip)
                success=bool(final < 0.15 and not contact and len(stop) == 0 and m["t"].max() >= 79.0),
                t_end=m["t"].max())


def main():
    seeds = sorted({int(re.search(r"rforest_s(\d+)_", f).group(1))
                    for f in glob.glob(os.path.join(LOGS, f"sim_rforest_s*_*{TAG}_2*.csv"))})
    rows = [r for s in seeds for meth in ("ours", "qponly") if (r := run_row(s, meth)) is not None]
    d = pd.DataFrame(rows)
    os.makedirs(OUT, exist_ok=True)
    d.to_csv(os.path.join(OUT, "results.csv"), index=False)
    pd.set_option("display.width", 200)
    print(d.round(3).to_string(index=False))
    p = d.pivot(index="seed", columns="method", values=["rms", "success"]).dropna()
    if len(p):
        both = p[(p[("success", "ours")] == True) & (p[("success", "qponly")] == True)]  # noqa: E712
        print(f"\nlayouts: {len(p)} | success ours {int(p[('success', 'ours')].sum())}/{len(p)}, "
              f"CBF-QP only {int(p[('success', 'qponly')].sum())}/{len(p)} | both succeed: {len(both)}")
        if len(both):
            r_o, r_q = both[("rms", "ours")].astype(float), both[("rms", "qponly")].astype(float)
            print(f"RMS where both succeed: ours {r_o.mean() * 100:.1f} +- {r_o.std(ddof=0) * 100:.1f} cm, "
                  f"CBF-QP only {r_q.mean() * 100:.1f} +- {r_q.std(ddof=0) * 100:.1f} cm; ours lower in "
                  f"{int((r_o < r_q).sum())}/{len(both)}")
            if len(both) >= 6:
                from scipy.stats import wilcoxon
                print("Wilcoxon signed-rank (ours < CBF-QP only): p =", wilcoxon(r_o, r_q, alternative="less").pvalue)


if __name__ == "__main__":
    main()
