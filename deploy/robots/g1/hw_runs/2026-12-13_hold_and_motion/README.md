# Hardware runs 2026-12-13 afternoon: first real hold and the motion tests

Two G1s in gantries, the box strapped to the four palms, coop NMPC with a fixed 4 IPOPT iterations
(commit 4a1d3c6). Summary and analysis: `doc/hardware_log.md` (2026-12-13 entries).

| RUN start | Scenario | Result |
|---|---|---|
| 16:21:14 | `stage2_hold` | clean 30 s hold; box rose 0.817 -> 0.837 m (goal 0.85), tilt ~2.4 deg |
| 16:44:11 | `stage3_motion` (0.3 m sideways) | lift / roll / pitch fine; box mocap degraded while walking (5 markers), stopped at 86.8 s (NO GOOD MEASUREMENT) |
| 17:33:12 | `stage3_motion` (0.3 m sideways), 7 box markers, new `payload_offset` | completed 100 s, no monitor events |
| 17:56:19 | `stage3_motion` (1 m out, 2 m back) | robots walked ~0.12 m/s at the 0.30 cap, did not follow turn commands, hand workspace barrier < 0, robot A vibrating: L2 + B at 106.4 s |

Files: `hw_*.csv.gz` coordinator logs (+ `_layout`, `_obstacles`), `coop_*_{a,b}.csv.gz` g1_ctrl logs
of each run, `*.txt` terminal output (coordinator `coop_hw_run_*`, robots `g1_ctrl_{a,b}_*`).

Plots: gunzip the coordinator log into `deploy/robots/g1/log/coop_nmpc/` and the g1_ctrl logs into
`deploy/robots/g1/log/deployment/`, copy the `.txt` files into `deploy/robots/g1/log/terminal/`, then

    python3 scripts/plot_coop_nmpc.py deploy/robots/g1/log/coop_nmpc/<run>.csv                # run report
    python3 scripts/plot_coop_walking.py deploy/robots/g1/log/coop_nmpc/<run>.csv --from 60   # walking diagnostics
