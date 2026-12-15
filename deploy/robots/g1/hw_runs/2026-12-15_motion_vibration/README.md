# Hardware runs 2026-12-15: stage3_motion after the camera upgrade, robot A's hands vibrate

9 cameras, rigid bodies re-created and all offsets recalibrated (`calibration/mocap_2026-12-15/`).
`stage3_motion`: up 5 cm / down 10 cm, roll +-15 deg, pitch +-15 deg, walk 1 m / 2 m back / home (130 s).
Summary and analysis: `doc/hardware_log.md` (2026-12-15 entry).

| RUN start | Solver | Result |
|---|---|---|
| 16:12:31 | wduHand 0.05 (as committed) | mocap clean; lift / roll fine; 5 Hz hand-command flips from the pitch on, worst in the holds after walking (both robots, robot A most); L2 + B (robot B) at 109.4 s |
| 16:39:24 | wduHand 0.5 (test, reverted) | robot A's hands oscillate from 16 s (lowering): box pitch loop, command monitor refused an 8.4 cm palm step at 19.3 s, L2 + B (robot A) at ~20 s |

Files: `hw_*.csv.gz` coordinator logs (+ `_layout`, `_obstacles`), `coop_*_{a,b}.csv.gz` g1_ctrl logs,
`*.txt` terminal output. Plots: gunzip into `deploy/robots/g1/log/{coop_nmpc,deployment,terminal}/`, then
`scripts/plot_coop_nmpc.py <run>.csv` and `scripts/plot_coop_walking.py <run>.csv --from 0`.
