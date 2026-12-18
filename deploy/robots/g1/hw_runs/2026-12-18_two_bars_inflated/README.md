# Hardware run 2026-12-18: two hanging bars, Obstacle_3 inflated (stage8_two_bars, repeat of 12-17 19:53)

Same experiment as `../2026-12-17_two_bars/` (19:53 run): from room (-1.39, 0.79), heading -87.7 deg, the box goes
under Obstacle_4 (over the path) and past Obstacle_3's end (on B's side, axis 1.01 m, bottom 0.89 m) to a goal 3.12 m
along and 0.9 m toward B's side, heading -90 deg at the goal; walk 75 s (peak 0.08 m/s). One change: **Obstacle_3's
radius is 0.25 m in the scenario** (real 0.125) so every barrier (box, palms, body) keeps ~12 cm more from it: on
12-17 B's elbow / upper arm (not in the NMPC model) brushed it.

Setup: mocap recalibrated today (`calibration/mocap_2026-12-18/`): G1_A re-created after a marker came off
(torso_offset_a = average of the two feet, heading +-2 deg) and payload_offset (box markers moved). NMPC 0dc7059
(trace heading cost), policy v2.5.

| Time | Result |
|---|---|
| 11:48 (before the run, standing in Velocity) | robot A tripped: right ankle pitch (motor 10) 46.8 > 45 Nm for 11 ms after a forward stick flick to 0.8 m/s for ~0.2 s while repositioning; shared stop -> both Passive. A's loop was also more jittery than B's (data-log write up to 9.4 ms, 592 late wakes vs 64). Restarted |
| 11:58:56 | **completed**: 1009/1009 solves (5 > 100 ms), no monitor events, both robots back to Velocity. Obstacle_3 moved at most 0.8 cm (12-17: 6.3 cm, the arm touch): **no contact** (confirmed by the operator). B's body >= 36 cm from Obstacle_3's surface (12-17: 26), B's palms >= 22 cm (9). Box <= 32 cm behind the reference, heading within 14 deg of it; final 7 cm from the goal, heading -103 deg (goal -90: the trailing robot sits at Obstacle_3's end) |

Logs: coordinator `hw_stage8_two_bars_2026-12-18_11-58-56.csv.gz` (+ `_layout`, `_obstacles`), robots
`coop_2026-12-18_11-58-52_a`, `coop_2026-12-18_11-58-51_b` (.csv.gz), coordinator output
`coop_hw_run_stage8_two_bars_2026-12-18_11-58-47.txt`, robot terminals `g1_ctrl_{a,b}_2026-12-18_11-32-*.txt` (with the
11:48 trip), the Velocity logs of the trip `velocity_2026-12-18_11-32-55_a`, `velocity_2026-12-18_11-46-20_b`.
Scenario as run: `stage8_two_bars.yaml`. Reports (not in git): `logs/coop_nmpc_reports/hw_stage8_two_bars_2026-12-18_11-58-56_{report,walking_diagnostics}.html`.
