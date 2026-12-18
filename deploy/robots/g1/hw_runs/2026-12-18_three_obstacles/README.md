# Hardware runs 2026-12-18 afternoon: three obstacles (stage9_here) - stopped at 12:51, COMPLETED at 13:28 with the palm constraint

Layout (room): Obstacle_4 low bar (axis 0.977 m, bottom 0.85, along x from -1.14 to -0.53, y 0.76; inflated to r 0.25
in the scenario), Obstacle_3 bar (axis 1.01, centre (0.89, -0.19); inflated to r 0.25), new Obstacle_2 vertical post
(top 0.58 m, r 0.125, at (0.89, 1.93); below the box and hands, only the bodies avoid it). Both bars too low to duck
under. Goal: the stage8 room goal (~(1.76, 0.0)), heading -90 deg, 86 s walk (peak ~0.08 m/s). Reactive only.
The planned start (`stage9_three.yaml`, box at room (-1.90, -0.35): Obstacle_4 beside A) was not used: the robots
started at (-1.78, 0.18), heading -92 deg (`stage9_here.yaml`), where **Obstacle_4 hangs on A's walking line**.
Sims (not here; scenarios in git): `stage9_three` with Obstacle_3 at 1.21 / r 0.125 deadlocked under it during the
-90 deg turn; with r 0.25 the formation swerved around it (completed, calm); with Obstacle_3 at its real 1.01 m the
swerve completed but the box shook / tilted up to 21 deg (bar at box height: the payload barrier's up/down push
flips). NMPC-only check of `stage9_here`: completed with a 34 deg swerve at Obstacle_4.
NMPC 0dc7059 + per-post mocap mapping (obstacles_mocap posts: [2]); mocap calibration `calibration/mocap_2026-12-18/`.

| Time | Result |
|---|---|
| 12:50 | NO START: the box on the hands was 4 deg rotated from the robots' midpoint used for the scenario: Obstacle_3 (2.6 m away) 20 cm off. Re-measured from the box |
| 12:51:57 | **command-monitor stop at t = 38.6 s** (A's left palm 35-36 deg from the carry pose). From t ~ 28 s A's body barrier held it >= 38 cm from Obstacle_4's surface (no contact) and the NMPC turned A away (+0.16 to +0.24 rad/s) to get around the bar: A 45 deg off its heading while the box stayed near its own (+11 deg; reference -20) -> palm twist. Robots held, no trip, back to Velocity |
| 13:28:59 | **completed** with the new NMPC palm-orientation constraint (each palm <= 25 deg from the carry pose relative to its robot, commit d268550) and the turn-step monitor limit relaxed 0.6 -> 0.7 rad/s (not needed: largest turn change 0.43). Start re-measured from the box (room (-1.908, 0.168), -90.5 deg). 1110/1110 solves, **no monitor events**, final 12 cm from the goal, heading -105 (goal -90). Swerve around Obstacle_4 (on A's line): heading up to 42 deg off the reference, box up to 61 cm behind, A and the box turning together (model palms <= 29 deg). **No contact**: bars moved <= 0.4 / 1.0 cm (tracking noise); A >= 38 cm from Obstacle_4, B >= 38 cm from Obstacle_3, both >= 1.1 m from the post |

Logs (13:28, completed): coordinator `hw_stage9_here_2026-12-18_13-28-59.csv.gz` (+ `_layout`, `_obstacles`), robots
`coop_2026-12-18_13-28-55_a`, `coop_2026-12-18_13-28-53_b`, output `coop_hw_run_stage9_here_2026-12-18_13-28-50.txt`,
terminals `g1_ctrl_{a,b}_2026-12-18_13-22-*.txt`, scenario as run `stage9_here_13-28.yaml`. Reports (not in git):
`logs/coop_nmpc_reports/hw_stage9_here_2026-12-18_13-28-59_{report,walking_diagnostics}.html`.
Logs (12:51): coordinator `hw_stage9_here_2026-12-18_12-51-57.csv.gz` (+ `_layout`, `_obstacles`); robots
`coop_2026-12-18_12-51-53_a`, `coop_2026-12-18_12-51-50_b` (the run), `coop_2026-12-18_12-50-15_a`, `..._12-50-14_b`
(NO START); coordinator output `coop_hw_run_stage9_here_2026-12-18_12-50-10.txt` (NO START), `..._12-51-47.txt` (run);
robot terminals `g1_ctrl_{a,b}_2026-12-18_12-41-*.txt`. Scenarios: `stage9_here.yaml` (as run at 12:51), `stage9_three.yaml`
(planned start). (coop_* logs at 12:10-12:36 in log/deployment are sims.)
