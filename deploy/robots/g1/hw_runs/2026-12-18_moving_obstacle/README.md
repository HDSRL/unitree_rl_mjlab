# Hardware runs 2026-12-18 late afternoon: three obstacles with Obstacle_3 MOVED by hand during the run (stage9_here)

Same experiment as `../2026-12-18_three_obstacles/` (13:28, completed): two low bars (Obstacle_4 on A's walking line,
Obstacle_3 at box height on B's side, both inflated to r 0.25 in the scenario) and the post Obstacle_2; goal at room
~(1.76, 0.0), heading -90 deg, 86 s walk. NMPC with the palm-orientation constraint (d268550), turn-step monitor
limit 0.7 rad/s (1fdc985). Obstacles tracked every step (tracked mode, 0.5 filter); the NMPC treats them as still over
its 2 s plan (no velocity prediction). New here: a person **moved Obstacle_3 during the run**.

| Time | Result |
|---|---|
| 13:56 | NO START: the box started 17 cm further toward +y (room (-1.921, 0.340)) than the scenario's start (obstacles 20-24 cm off). Scenario re-measured from that start (where Obstacle_4 hangs between the box and A: not recommended) |
| 13:58:11 | Obstacle_3 pushed **14 cm toward the formation in ~0.6 s (~0.25 m/s)** at t ~ 59 s: barriers jumped to -0.41, the NMPC pulled the box and hands away hard, and **A's right wrist roll went 1.35 -> 1.76 rad in ~1.2 s and hit its 1.775 safety limit** -> A Passive, shared stop -> B Passive. Until then the run was normal (swerve at Obstacle_4 done, A >= 42 cm from it) |
| 14:05:26 | robots moved back near the 13:28 start (box at room (-1.894, 0.09), -90.5 deg; scenario re-measured). Obstacle_3 moved by hand **slowly**: up to 22 cm between t ~ 66 and 112 s (peak ~16 cm/s), ending ~(-10, -4) cm from its start. **Completed**: 1114/1114 solves, no monitor events, final 9 cm from the goal, -102 deg. A >= 38 cm from Obstacle_4, B >= 37 cm from Obstacle_3 (start positions); palms <= 27 deg; largest turn-command change 0.41 rad/s per step. A's right wrist roll peaked at 1.64 rad (limit 1.775: 0.14 rad margin) |

Lessons: the controller follows a slowly moved obstacle (tracked, re-planned every 0.1 s); a fast push toward the
formation (~0.25 m/s) is beyond it (no velocity prediction) and, with A's right wrist roll only ~0.4 rad from its
safety limit in the carry pose, ends in a wrist trip. Move obstacles at <= ~5-15 cm/s and not straight at the arms.

Logs per run:
| Run | Coordinator log | Robot logs (g1_ctrl, A / B) | Coordinator output |
|---|---|---|---|
| 13:56 | - (NO START) | `coop_2026-12-18_13-56-35_a`, `coop_2026-12-18_13-56-40_b` | `coop_hw_run_stage9_here_2026-12-18_13-56-32.txt` |
| 13:58 | `hw_stage9_here_2026-12-18_13-58-11` | `coop_2026-12-18_13-58-05_a`, `coop_2026-12-18_13-58-07_b` | `coop_hw_run_stage9_here_2026-12-18_13-58-01.txt` |
| 14:05 | `hw_stage9_here_2026-12-18_14-05-26` | `coop_2026-12-18_14-05-17_a`, `coop_2026-12-18_14-05-20_b` | `coop_hw_run_stage9_here_2026-12-18_14-05-14.txt` |

Robot terminals: `g1_ctrl_{a,b}_2026-12-18_13-22-*.txt` (13:28-13:59, with the 13:59 wrist trip),
`g1_ctrl_{a,b}_2026-12-18_14-01-*.txt` (14:05). Scenario as run at 14:05: `stage9_here_14-05.yaml`.
Reports (not in git): `logs/coop_nmpc_reports/hw_stage9_here_2026-12-18_{13-58-11,14-05-26}_report.html`,
`..._14-05-26_walking_diagnostics.html`. (coop_* logs at 13:06-13:14 in log/deployment are sims.)
