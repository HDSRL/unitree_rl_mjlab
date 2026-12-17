# Hardware runs 2026-12-16 evening: carrying the box over cylinders and back (reactive CBF lift)

Two G1s carry the box (strapped to the palms, heavier box of 12-15) 1.30 m to room +x over four cylinders
(r 0.125 m, 2 x 2 on a 56 cm platform), pause 5 s, and carry it back. The box is first lowered to 0.80 m and the
reference stays at 0.80 m while walking, so any lift or tilt over the cylinders is the barriers' reaction.
Obstacles come from mocap (Motive bodies Obstacle_1..4, latched once at the start).

Setup: NMPC as in commit 52eda5f (N 20, Ts 0.1 s, 4 IPOPT iterations, hand workspace 0.10 / 0.05 / 0.12 m,
base and box speed caps 0.3 m/s), policy v2.5, mocap calibration `calibration/mocap_2026-12-15/`.
From 18:48 on: obstacle heights from mocap too (top = marker z - 0.02 m; start refused if a top is > 5 cm
from the scenario's; code after 52eda5f). Analysis: `doc/hardware_log.md` (2026-12-16 evening).
Robot A stands at room +y, robot B at room -y.

## All runs

| Time | Kind | Scenario | Cylinder tops (A side / B side) | Result |
|---|---|---|---|---|
| 18:09 | shadow | `stage6_over_back` | 0.90 / 0.90 (YAML) | NO START: Obstacle_1 / _2 swapped in Motive (renamed, bridge restarted) |
| 18:16:08 | shadow | `stage6_over_back` | 0.90 / 0.90 (YAML) | clean; obstacles 2.4-6.1 cm from expected |
| 18:20:38 | run | `stage6_over_back` | 0.90 / 0.90 (YAML) | stalled over the first pair: box 0.76 of 1.30 m, box palm plane max 0.92 m (needs ~0.96); B's right palm 5.9 cm from Obstacle_2; workspace barrier -0.51, 121 solves > 100 ms (max 176). No contact, returned |
| 18:33:51 | run | `stage6_over_back` | 0.90 / 0.90, platform ~6 cm toward A | same stall (0.72 m); now A's left palm 5.9 cm from Obstacle_1; workspace -0.19, 8 slow solves |
| 18:48:04 | shadow | `stage6_over_back` | 0.849 / 0.845 (mocap) | clean; first run with heights from mocap |
| 18:50:01 | run | `stage6_over_back` | 0.849 / 0.845 (mocap) | **completed**: over both pairs to 1.32 m and back; box lifted 0.80 -> 0.91 m by the barriers; box bottom >= 2.9 cm above the tops, palms >= 6.4 cm from the cylinders; tilt -2 to +3 deg; 4 solves > 100 ms (max 109); final box 2.6 cm from the goal |
| 19:16:43 | run (no shadow) | `stage6_over_tilt` | 0.865 / 0.71 (mocap) | **completed** to 1.33 m and back; box tilted A's end up by at most 3.8 deg (level run: -2 deg), A's end bottom 0.99 vs B's 0.95: mostly lifted level, B's end rose 9 cm it did not need. Box >= 5.0 cm above the tops; A's right hand workspace barrier -0.35, 19 solves > 100 ms (max 123); final box 2.6 cm from the goal |

Why 18:20 / 18:33 stalled: on hardware the box sits ~5 cm lower relative to the palms than in the model, so
0.90 m tops needed palms at ~1.0 m, beyond the hand workspace (~0.97). Fixed by lower cylinders (~0.85) with
heights from mocap. Why 19:16 tilted little: the tall cylinders are under the inner half of A's side of the
box (x -0.265 .. -0.015 in the box frame), where a tilt about the box centre raises the box little (12 cm would
need ~40 deg), and a tilt about B's end raises A's hands beyond their reach; lifting level is cheaper.

## Logs per run

| Run | Coordinator log | Robot logs (g1_ctrl, A / B) | Coordinator output |
|---|---|---|---|
| 18:09 shadow | - (no RUN) | `coop_2026-12-16_18-09-39_a`, `coop_2026-12-16_18-09-41_b` | `coop_hw_shadow_stage6_over_back_2026-12-16_18-09-13.txt` |
| 18:16 shadow | `hw_stage6_over_back_shadow_2026-12-16_18-16-08` | `coop_2026-12-16_18-15-58_a`, `coop_2026-12-16_18-16-01_b` | `coop_hw_shadow_stage6_over_back_2026-12-16_18-15-51.txt` |
| 18:20 run | `hw_stage6_over_back_2026-12-16_18-20-38` | `coop_2026-12-16_18-20-29_a`, `coop_2026-12-16_18-20-28_b` | `coop_hw_run_stage6_over_back_2026-12-16_18-20-20.txt` |
| 18:33 run | `hw_stage6_over_back_2026-12-16_18-33-51` | `coop_2026-12-16_18-33-45_a`, `coop_2026-12-16_18-33-41_b` | `coop_hw_run_stage6_over_back_2026-12-16_18-33-37.txt` |
| 18:48 shadow | `hw_stage6_over_back_shadow_2026-12-16_18-48-04` | `coop_2026-12-16_18-47-59_a`, `coop_2026-12-16_18-47-57_b` | `coop_hw_shadow_stage6_over_back_2026-12-16_18-47-47.txt` |
| 18:50 run | `hw_stage6_over_back_2026-12-16_18-50-01` | `coop_2026-12-16_18-49-54_a`, `coop_2026-12-16_18-49-56_b` | `coop_hw_run_stage6_over_back_2026-12-16_18-49-44.txt` |
| 19:16 run | `hw_stage6_over_tilt_2026-12-16_19-16-43` | `coop_2026-12-16_19-16-37_a`, `coop_2026-12-16_19-16-38_b` | `coop_hw_run_stage6_over_tilt_2026-12-16_19-16-32.txt` |

Coordinator logs are `<name>.csv.gz` with `<name>_layout.csv` (grasp geometry) and `<name>_obstacles.csv` (the
obstacles as latched: x, y, z = sphere centre, radius). Robot logs are `<name>.csv.gz`. Both robots ran one
g1_ctrl session for the whole evening: `g1_ctrl_a_2026-12-16_18-05-42.txt`, `g1_ctrl_b_2026-12-16_18-05-44.txt`.

Scenarios as run: `stage6_over_back.yaml` here is the 18:48 / 18:50 version (expected tops 0.86, heights
from mocap, position limit 15 cm); 18:16-18:33 used its 52eda5f version (tops 0.90 from the YAML, limit 10 cm).
`stage6_over_tilt.yaml`: the 19:16 run.

Plots: gunzip into `deploy/robots/g1/log/{coop_nmpc,deployment}/`, copy the `.txt` into `log/terminal/`, then
`scripts/plot_coop_nmpc.py <run>.csv` and `scripts/plot_coop_walking.py <run>.csv`. Generated reports (not in
git): `logs/coop_nmpc_reports/hw_stage6_over_{back,tilt}_2026-12-16_*_{report,walking_diagnostics}.html` and
`hw_stage6_over_tilt_2026-12-16_19-16-43_tilt.html` (box tilt, level vs uneven).
