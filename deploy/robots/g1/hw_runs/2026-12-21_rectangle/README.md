# Hardware run 2026-12-21 13:32: RECTANGLE trajectory tracking, robots in line, turning in place at the corners (stage11_rect_left)

The box, taped to both robots' palms (the 2 kg box), carried around a rectangle 2.0 m (room y) x 2.5 m (room x) with the
robots in line on every side and a 90 deg formation turn in place at each corner. The robots were set up at the room's
+y end (box at room (-1.334, 1.300), heading -90.5 deg; A on the +y side), so the rectangle of `stage11_rect` (first
leg toward A, right turns; MuJoCo-tested twice, 13:00 and 13:05) was mirrored: `stage11_rect_left`, first leg 2.0 m
toward **B (B leads walking backward, A follows forward)** to room -y, then **left** turns: 2.5 m to +x, 2.0 m to +y,
2.5 m to -x back to the start, and a last turn back to the start heading. Quintic timing per segment: sides 2.0 m in
25 s and 2.5 m in 31 s (peak 0.15 m/s), turns 90 deg in 12 s (peak 0.25 rad/s). No obstacles; monitors at defaults.
The mirrored scenario was checked on the ideal model only (robots up), the right-turn version in MuJoCo.

| Time | Result |
|---|---|
| 13:00, 13:05 | MuJoCo sims of `stage11_rect` (right turns, same sizes and timing): completed, box error mean 1.0 / max 4.1-4.5 cm, heading <= 4.8 deg |
| 13:32:58 | **All four sides and three turns completed** (1521 solves), box back at the start (1.4 cm). **Stopped at t = 152.5 s, at the start of the last turn**, by the mocap safety stop: G1_B lost for 3 cycles (0.29 s) at room (-1.85, 1.22) (B swinging toward -x at the start corner); NMPC stopped, robots stood holding the box. No trips. Reported up to the stop |

Results (13:32, `hw_stage11_rect_left_2026-12-21_13-32-58`, t = 4-152 s):

| Segment | Box error mean / max [cm] | Heading error max [deg] |
|---|---|---|
| side 1 (2.0 m, -y) | 2.3 / 5.3 | 3.0 |
| turn 1 | 3.8 / 10.4 | 24.8 |
| side 2 (2.5 m, +x) | 5.0 / 10.8 | 10.9 |
| turn 2 | 7.5 / 15.7 | 28.5 |
| side 3 (2.0 m, +y) | 19.7 / 39.8 | 14.2 |
| turn 3 | 6.1 / 12.7 | 15.9 |
| side 4 (2.5 m, -x) | 23.2 / 54.7 | 8.4 |

- **The shape was tracked; the timing lagged.** Across the path the box stayed within -2.7..+8.6 cm of the rectangle;
  along it the box fell up to 54.6 cm behind the time-based reference on sides 3 and 4 (and caught up while the
  reference paused in the turns). Height error -2.8..-0.7 cm, box tilt <= 4.9 deg.
- **Walking speed:** the real robots walked at ~45% of the commanded forward speed (commanded 0.30, actual 0.13-0.14
  m/s on sides 1-2, where the NMPC was at its 0.3 m/s bound and the lag stayed <= 5 cm).
- **Turning (the cause of the large errors): robot A turned at only 0.14-0.19 rad/s while commanded 0.51-0.59**, and
  ended each 90 deg turn 25-45 deg behind (A +63 / +45 / +62 deg; B +80 / +79 / +86; box +77 / +77 / +86, catching up
  within ~6 s). The NMPC kept turning the box with the hands, which twisted the box against A's body: **A's hand-
  workspace barriers went negative (left down to -4.8 at t = 121 s, the end of turn 3; right -2.2)**, A's hand-torso
  barriers to -0.01. Turn 2 also left the robots 9 cm closer (A-B 1.11 -> 1.02 m), which put A's left hand at its torso
  margin (h ~ 0) for side 3: with that constraint active the NMPC could not walk A faster (commands 0.23-0.26 instead of
  the 0.3 bound), so the box fell behind on sides 3 and 4. B's barriers stayed >= 0.02.
- Commands smooth (largest change 0.06 per 0.1 s step). Solves: median 63 ms, max 123 ms, 11 over 100 ms (periodic
  spikes, as on 12-19). Joints: A's right wrist roll 1.13..1.59 rad (margin 0.18), B's 1.19..1.40.
- Room covered: robots x -1.85..1.71, y -1.25..1.84 m.

Lessons: straight in-line sides track to ~2-5 cm when the reference speed is within what the robots actually walk
(~0.45x command, so <= ~0.13 m/s at the 0.3 bound). In-place formation turns are the weak point on hardware (the sim
turned with <= 4.8 deg heading error): robot A's achievable turn rate is ~0.15-0.19 rad/s, so 90 deg in 12 s
(peak 0.25 rad/s) is too fast; ~20 s turns (peak 0.15 rad/s) and slightly slower sides would match the robots.

Logs:
| Run | Coordinator log | Robot logs (g1_ctrl, A / B) | Coordinator output |
|---|---|---|---|
| 13:32 | `hw_stage11_rect_left_2026-12-21_13-32-58` (+ `_layout`, `_obstacles`) | `coop_2026-12-21_13-32-54_a`, `coop_2026-12-21_13-32-52_b` | `coop_hw_run_stage11_rect_left_2026-12-21_13-32-40.txt` |

Robot terminals: `g1_ctrl_{a,b}_2026-12-21_13-23-*.txt`. Scenario as run: `stage11_rect_left_13-32.yaml`. Reference sim
(right turns, same sizes and timing): `sim_stage11_rect_2026-12-21_13-05-01.csv.gz`.
Plots: `hw_stage11_rect_left_13-32_plot.png` (top view, tracking, roll, commands; `plot_trajectory_run.py`),
`hw_stage11_rect_left_13-32_detail_vs_sim.png` (box error vs the sim, along / across the path, heading, A's hand
barriers, solve time; `plot_vs_reference_run.py <run.csv> <reference.csv> <out.png> "<title>"`).
