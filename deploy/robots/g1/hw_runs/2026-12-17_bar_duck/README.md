# Hardware runs 2026-12-16 / 17: ducking the box under a hanging bar (reactive CBF duck)

Two G1s carry the box (strapped, heavier box of 12-15). The box is raised to 0.90 m and carried sideways (room
+x) under a horizontal cylinder hung from above (the stage-6 cylinder: radius 0.125 m, 0.61 m long, hung along
the walk, between the robots), to 0.90 m past its far end, then back. The reference stays at 0.90 m while
walking: any duck is the barriers' reaction.

How the bar reaches the NMPC (no solver change): Motive body Obstacle_3 (made with the cylinder upright, markers
on its +x end) -> axis = body z, centre = marker end - axis (0.305 + 0.02 m) -> 6 spheres along the axis
(every 0.102 m, radius 0.135 m) in the solver's 6 obstacle slots, rebuilt every step (tracked mode). Start
refused if the bar is > 15 cm (top view) or its axis > 5 cm in height from the scenario, or > 15 deg from
horizontal / 30 deg from the expected direction. Per-step obstacle slots logged (obs<l>_x,y,z,r,on).
NMPC as in commit 52eda5f (4 IPOPT iterations, hand workspace 0.10 / 0.05 / 0.12 m, speed caps 0.3 m/s),
policy v2.5, mocap calibration `calibration/mocap_2026-12-15/`. Robot A at room +y, robot B at room -y.
Analysis: `doc/hardware_log.md` (2026-12-17).

## All runs

| Time | Kind | Bar (axis height, along the walk) | Result |
|---|---|---|---|
| 12-16 20:28:14 | run | 1.12 m, 0.78 m (goal 1.985 m) | **detour, stopped by the grasp monitor**: too low to duck under (box needed a palm plane <= 0.67 m, hands reach ~0.73 m). Blocked at 0.25 m while the timed reference ran ~1.7 m ahead, the NMPC turned the formation ~100 deg (box yaw -88 -> +14 deg) and walked the robots around the bar's ends (B 0.39 m from the far end, shoulder high; base barrier -0.067). At t = 42 s a palm twisted 20 deg from its grasp -> stop, robots held. Then, 53 s after RB+Y, robot A (leaning 7 deg in the stretched pose) went 6 -> 15 deg tilt in 0.2 s with no command change (outside disturbance while unstrapping?) -> safety trip, both Passive |
| 12-17 17:45 | run | 1.27 m, 1.02 m | NO START: the bar 24.4 cm farther along the walk than the scenario expected (limit 15 cm); the scenario was matched to the start (bar 1.02 m, goal 2.225 m) |
| 12-17 17:48:23 | run | **1.27 m** (bottom 1.145), 1.02 m, goal 2.225 m | **completed**: box ducked 0.87 -> 0.795 m under the bar both ways (19 s under it), box top >= 7.1 cm under the bar's bottom (real box to bar surface >= 8.2 cm), heading within 4.6 deg, <= 2.6 cm sideways, goal reached at room x ~2.08 (mocap clean there, no rejections), back within 1 cm. 859/859 solves (median 61 ms, 6 > 100 ms), barriers >= -0.019 (payload), -0.01 (bases), +0.14 (hands), +0.40 (workspace). No monitor events |

The bar height window (with these hand limits): axis below ~1.19 m (sim) / ~1.16 m (hardware, the box sits
~4 cm lower in the hands) -> the box cannot fit under -> blocked, and the timed reference pulls the formation
into a detour around the bar; above ~1.30 m -> no visible duck. Sims before the runs: `stage7_duck_hw` at
1.14 m (detour, as on hardware) and 1.247 m (passes, 8.7 cm clearance); `duck_osc_*` (moving bar, sim only).

## Logs per run

| Run | Coordinator log | Robot logs (g1_ctrl, A / B) | Coordinator output |
|---|---|---|---|
| 12-16 20:28 | `hw_stage7_duck_hw_2026-12-16_20-28-14` | `coop_2026-12-16_20-27-47_a`, `coop_2026-12-16_20-28-09_b`; after it (tilt trip): `velocity_2026-12-16_20-30-35_a`, `velocity_2026-12-16_20-30-27_b` | `coop_hw_run_stage7_duck_hw_2026-12-16_20-27-30.txt` |
| 12-17 17:45 | - (no RUN) | `coop_2026-12-17_17-45-54_a`, `coop_2026-12-17_17-45-52_b` | `coop_hw_run_stage7_duck_hw_2026-12-17_17-45-23.txt` |
| 12-17 17:48 | `hw_stage7_duck_hw_2026-12-17_17-48-23` | `coop_2026-12-17_17-48-16_a`, `coop_2026-12-17_17-48-19_b` | `coop_hw_run_stage7_duck_hw_2026-12-17_17-48-11.txt` |

Robot terminals: 12-16 `g1_ctrl_{a,b}_2026-12-16_20-18-1*.txt`, 12-17 `g1_ctrl_{a,b}_2026-12-17_17-40-0*.txt`.
Scenarios: `stage7_duck_hw.yaml` here is the 17:48 version; the 12-16 20:28 run used bar [-0.04, 0.78, 1.12] and
goal 1.985 m (otherwise the same). `stage7_duck.yaml`: the sim design (bar at 1.22 m).

Plots: gunzip into `deploy/robots/g1/log/{coop_nmpc,deployment}/`, copy the `.txt` into `log/terminal/`, then
`scripts/plot_coop_nmpc.py <run>.csv` and `scripts/plot_coop_walking.py <run>.csv`. Generated (not in git):
`logs/coop_nmpc_reports/hw_stage7_duck_hw_2026-12-17_17-48-23_{report,walking_diagnostics,duck}.html`.
