#!/usr/bin/env python3
"""Per-step metrics of the CLOSED-LOOP ablation runs (MuJoCo, two walking G1s), for the RA-L plots.

    python3 deploy/robots/g1/nmpc/ablation/closed_loop_metrics.py

For every run in RUNS (study, label, scenario, log tag) it takes the newest coordinator log
deploy/robots/g1/log/coop_nmpc/sim_<scenario>_<tag>_*.csv and writes
deploy/robots/g1/log/coop_ablation/closed_loop/<study>_<label>.csv (per NMPC step) and summary.csv (one row per run).

Per step (from the MEASURED state x of the log, i.e. what the robots and the box really did):
  t                 time since RUN [s]
  ok                coordinator: 1 solved and sent, 0 failed, 2 paused, 3 held by the command monitor, 5 held (meas.)
  solve_ms          NMPC solve time
  err_pos, err_rot  payload position [m] / orientation [deg] error to the reference
  clr_box           box (real size, centre 0.14 m above the palm plane) to the nearest obstacle surface [m]
  clr_base          robot footprint (0.25 m circle) to the nearest post (top view; hanging bars z > 1.0 m excluded) [m]
  ws                largest hand workspace value e' Pws e (> 1: a hand outside its ellipsoid)
  palm_deg          largest palm rotation from the carry pose relative to its pelvis [deg]
  contact_N         sim: contact force between the box and anything but the palms (e.g. a solid bar) [N]
  tape_N            sim: largest tape force [N]
  palm_err          largest distance of a palm from its commanded target [m] (the policy lagging / sagging)
Negative clearance = contact (geometry; posts and bars are visual only in the sim unless the scene was made with
--solid-bars, then contact_N measures it).
"""
import glob
import os

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.normpath(os.path.join(HERE, "../../log/coop_nmpc"))
OUT = os.path.normpath(os.path.join(HERE, "../../log/coop_ablation/closed_loop"))

HALF = np.array([0.295, 0.1925, 0.0825])   # box half sizes [m]
BOX_DZ = 0.14                              # box centre above the palm plane
RHO_B = 0.25                               # robot footprint radius
XIBAR = np.array([[0.28, 0.13, 0.10], [0.28, -0.13, 0.10], [0.28, 0.13, 0.10], [0.28, -0.13, 0.10]])
WS = np.array([0.10, 0.05, 0.12])
ZBAR = 0.75
ROB = [0, 0, 1, 1]

# (study, label, scenario, tag) -- tag "" = the untagged runs (mass)
RUNS = [
    ("A", "K0", "forest", "K0"), ("A", "K2", "forest", "K2"), ("A", "K6", "forest", "ours"),
    ("A", "K10", "forest", "K10"), ("A", "K14", "forest", "K14"),
    ("B", "M1", "slalom", "S1x1"), ("B", "M2", "slalom", "S2x1"), ("B", "M4", "slalom", "nominal4"),
    ("B", "M6", "slalom", "S3x2"), ("B", "M8", "slalom", "S4x2"),
    ("C", "N5", "forest", "N5"), ("C", "N10", "forest", "N10"), ("C", "N15", "forest", "N15"),
    ("C", "N20", "forest", "ours"), ("C", "N30", "forest", "N30"),
    ("D", "duck_all", "stage7_duck", "all_solid"), ("D", "duck_noII", "stage7_duck", "noII_solid"),
    ("D", "s9_full", "stage9_here", "full"), ("D", "s9_noII", "stage9_here", "dII"),
    ("D", "s9_noIV", "stage9_here", "dIV"), ("D", "s9_noVo", "stage9_here", "dVo"), ("D", "s9_noVI", "stage9_here", "dVI"),
    ("E", "d0", "advisor", "d0"), ("E", "d100", "advisor", "d100"), ("E", "d200", "advisor", "d200"),
    ("E", "d300", "advisor", "d300"),
    # repeats 2-4 of the delay study (run-to-run variability; record_closed_loop_repeats.sh)
    *[("E", f"d{ms}_r{r}", "advisor", f"d{ms:03d}_r{r}") for r in (2, 3, 4) for ms in (0, 100, 200, 300)],
    # delay study on the figure 8 of the mass study (mass_eight_2kg), 3 repeats per delay (record_delay_eight.sh)
    *[("E8", f"d{ms}_r{r}", "mass_eight_2kg", f"eight_d{ms:03d}_r{r}") for r in (1, 2, 3) for ms in (0, 100, 200, 300, 500)],
    ("F", "forest_ours", "forest", "ours"), ("F", "forest_cbfqp", "forest", "cbfqp"),
    ("F", "slalom_ours", "slalom", "nominal4"), ("F", "slalom_cbfqp", "slalom", "cbfqp"),
    ("F", "forest_kim", "forest", "kim"), ("F", "slalom_kim", "slalom", "kim"),
    ("F", "forest_qponly", "forest", "qponly"), ("F", "slalom_qponly", "slalom", "qponly"),
    ("M", "2kg", "mass_eight_2kg", ""), ("M", "4kg", "mass_eight_4kg", ""), ("M", "6kg", "mass_eight_6kg", ""),
    ("M", "8kg", "mass_eight_8kg", ""), ("M", "10kg", "mass_eight_10kg", ""),
]


def newest_log(scen, tag):
    pat = f"sim_{scen}_{tag}_2*.csv" if tag else f"sim_{scen}_2*.csv"
    files = [f for f in glob.glob(os.path.join(LOGS, pat)) if not f.endswith(("_layout.csv", "_obstacles.csv"))]
    return max(files, key=os.path.getmtime) if files else None


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def metrics(f):
    d = pd.read_csv(f)
    d = d[d["ok"] >= 0].reset_index(drop=True)
    obs = pd.read_csv(f[:-4] + "_obstacles.csv").values if os.path.exists(f[:-4] + "_obstacles.csv") else np.zeros((0, 4))
    X = d[[f"x{i}" for i in range(66)]].values
    rows = []
    for k in range(len(d)):
        x = X[k]
        po = x[54:57]
        Ro = x[57:66].reshape(3, 3, order="F")
        c = po + Ro @ np.array([0, 0, BOX_DZ])
        clr_box, clr_base = 9.0, 9.0
        for o in obs:
            q = Ro.T @ (o[:3] - c)
            clr_box = min(clr_box, np.linalg.norm(q - np.clip(q, -HALF, HALF)) - o[3])
            if o[2] <= 1.0:
                for i in (0, 1):
                    clr_base = min(clr_base, np.hypot(x[3 * i] - o[0], x[3 * i + 1] - o[1]) - o[3] - RHO_B)
        ws, palm = 0.0, 0.0
        for h in range(4):
            i = ROB[h]
            pB = np.array([x[3 * i], x[3 * i + 1], ZBAR])
            RB = rotz(x[3 * i + 2])
            ph = x[6 + 12 * h: 9 + 12 * h]
            Rh = x[9 + 12 * h: 18 + 12 * h].reshape(3, 3, order="F")
            e = RB.T @ (ph - pB) - XIBAR[h]
            ws = max(ws, float(np.sum(e ** 2 / WS ** 2)))
            Rrel = RB.T @ Rh
            palm = max(palm, np.degrees(np.arccos(np.clip(0.5 * (np.trace(Rrel) - 1), -1, 1))))
        Rd = np.array([d.at[k, f"ref{3 + i}"] for i in range(9)]).reshape(3, 3, order="F")
        err_rot = np.degrees(np.arccos(np.clip(0.5 * (np.trace(Rd.T @ Ro) - 1), -1, 1)))
        err_pos = np.linalg.norm(po - np.array([d.at[k, "ref0"], d.at[k, "ref1"], d.at[k, "ref2"]]))
        palm_err = max(np.sqrt(sum((d.at[k, f"cmd_{h}_{a}"] - d.at[k, f"meas_{h}_{a}"]) ** 2 for a in "xyz"))
                       for h in ("1L", "1R", "2L", "2R"))
        rows.append(dict(t=d.at[k, "t"], ok=d.at[k, "ok"], solve_ms=d.at[k, "solve_ms"], err_pos=err_pos,
                         err_rot=err_rot, clr_box=clr_box, clr_base=clr_base, ws=ws, palm_deg=palm,
                         contact_N=d.at[k, "fn_other"],
                         tape_N=max(d.at[k, f"tape_f_{h}"] for h in ("1L", "1R", "2L", "2R")), palm_err=palm_err))
    return pd.DataFrame(rows)


def main():
    os.makedirs(OUT, exist_ok=True)
    summary = []
    for study, label, scen, tag in RUNS:
        f = newest_log(scen, tag)
        if f is None:
            print(f"missing: {study} {label} ({scen}, tag '{tag}')")
            continue
        m = metrics(f)
        m.to_csv(os.path.join(OUT, f"{study}_{label}.csv"), index=False)
        run = m[m["ok"] == 1]
        stop = m[m["ok"].isin([2, 3, 5])]
        summary.append(dict(study=study, label=label, scenario=scen, steps=len(m), solved_sent=len(run),
                            t_end=m["t"].max(), stopped_at=stop["t"].min() if len(stop) else np.nan,
                            solve_med=m["solve_ms"][m["solve_ms"] > 0].median(),
                            solve_p95=m["solve_ms"][m["solve_ms"] > 0].quantile(0.95),
                            track_rms=float(np.sqrt(np.mean(m["err_pos"] ** 2))), track_max=m["err_pos"].max(),
                            final_err=m["err_pos"].iloc[-1], clr_box_min=m["clr_box"].min(),
                            clr_base_min=m["clr_base"].min(), ws_max=m["ws"].max(), palm_max=m["palm_deg"].max(),
                            contact_max=m["contact_N"].max(), tape_max=m["tape_N"].max(),
                            palm_err_rms=float(np.sqrt(np.mean(m["palm_err"] ** 2))), log=os.path.basename(f)))
        print(f"{study} {label:12s} {os.path.basename(f)}")
    pd.DataFrame(summary).to_csv(os.path.join(OUT, "summary.csv"), index=False)
    print("wrote", os.path.join(OUT, "summary.csv"))


if __name__ == "__main__":
    main()
