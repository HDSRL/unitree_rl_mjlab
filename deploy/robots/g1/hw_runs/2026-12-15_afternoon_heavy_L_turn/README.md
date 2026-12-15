# Hardware runs 2026-12-15 afternoon: heavier box, L-shaped walk, walk-turn-walk

Same day and calibration as `../2026-12-15_motion_vibration/` (9 cameras, `calibration/mocap_2026-12-15/`),
solver back to wduHand 0.05, 4 fixed IPOPT iterations. The box made heavier (sim stand-in: 2 kg);
`grasp_monitor: {start_z_m: 0.1}`. Summary and analysis: `doc/hardware_log.md` (2026-12-15 afternoon entry).

| RUN start | Scenario | Result |
|---|---|---|
| (17:41, no RUN) | `stage3_motion` | NO START: robot A's palm 5.2 cm vertically from its nominal grasp (limit then 5 cm) |
| 17:45:59 | `stage3_motion` (up 5 / down 10 cm, roll / pitch +-15 deg, 1 m / 2 m walk) | completed 130 s; arm shake in the holds 0.05-0.10 (1.5 kg at 16:12: 0.33-0.45) |
| 18:07:11 | `stage4_L` (3 m to room +x, then 2 m to room -y) | stopped at 54.5 s: mocap lost G1_A at room (+1.46, +1.7), robots held (correct) |
| 18:19:57 | `stage4_L` (2 m to room +x in 50 s, 1 m to room -y in 40 s) | completed 110 s, box within 1.7 cm of the goal; cleanest walk so far |
| 18:33:29 | `stage5_turn` (2 m to room +x, turn -90 deg in 20 s, 1 m sideways) | completed 135 s; robots turned (gyro up to 0.29 rad/s at 0.41-0.45 commanded) |

Files: `hw_*.csv.gz` coordinator logs (+ `_layout`, `_obstacles`), `coop_*_{a,b}.csv.gz` g1_ctrl logs
(each listed in the `g1_ctrl_{a,b}_*.txt` terminal logs here), `coop_hw_run_*.txt` coordinator output.
Plots: gunzip into `deploy/robots/g1/log/{coop_nmpc,deployment}/`, copy the `.txt` into `log/terminal/`, then
`scripts/plot_coop_nmpc.py <run>.csv` and `scripts/plot_coop_walking.py <run>.csv`.
