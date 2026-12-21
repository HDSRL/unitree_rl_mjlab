# Hardware runs 2026-12-21: RECTANGLE trajectory tracking 2.0 x 2.5 m, robots in line, turning in place at the corners (13:32, 15:10, 15:35, 15:50)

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

**Update (15:50): the turning problem was most likely robot A's GANTRY pulling it (identified by the operator at 15:35;
with the gantry freed at 15:50, A turned in place at 0.16-0.19 rad/s like B and the rectangle tracked to 1.4 cm).**
The analysis below attributes the 13:32 lag to A's turn response; read "A could not turn" as "A was held back".

Lessons: straight in-line sides track to ~2-5 cm when the reference speed is within what the robots actually walk
(~0.45x command, so <= ~0.13 m/s at the 0.3 bound). In-place formation turns are the weak point on hardware (the sim
turned with <= 4.8 deg heading error): robot A's achievable turn rate is ~0.15-0.19 rad/s, so 90 deg in 12 s
(peak 0.25 rad/s) is too fast; ~20 s turns (peak 0.15 rad/s) and slightly slower sides would match the robots.

## 15:10: the same with 20 s turns (stage11_rect_left, config `stage11_rect_left_15-10.yaml`)

Box at room (-1.523, 0.646), heading -88.1 deg (the robots' spot; the robots reached y -1.88, x -2.05 with tracking
fine). **Completed** (1998/1998 solves, no mocap loss), but box error mean 6.5 / max 33.9 cm (33 cm behind on side 3),
heading up to 50 deg; turns 1-2 nearly complete (box +80 / +86 deg), **turns 3-4 only +51 / +64 deg** (A +47 / +48,
B +67 / +75); the run ended 12 cm / -27 deg off (4 s end hold too short). Robots squeezed to 1.01-1.02 m apart.
Most likely the gantry again (see 15:35). Plot `hw_stage11_rect_left_15-10_plot.png`.

## 15:35: 20 s turns + a 10 s hold after each turn (stage11_rect_left_hold) - gantry pulling robot A

Completed (2396 solves) but **robot A barely turned even with the holds** (after each hold: A +81 / +47 / +43 / +39 deg,
B +86 / +83 / +76 / +72), box error max 34.3 cm, heading up to 36.7 deg, final 25 cm / -26 deg. **Operator: A's gantry
was pulling it.** Logs archived; not a controller result.

## 15:50: the same, gantry fixed - **completed, tracks like the figure 8**

Config `stage11_rect_left_hold_15-50.yaml`: sides 2.0 m in 25 s / 2.5 m in 31 s (peak 0.15 m/s), turns 90 deg in 20 s
(peak 0.15 rad/s), a 10 s hold after each turn (the reference waits), 236 s. Start box (-1.525, 0.746), -87.8 deg.

| Time | Result |
|---|---|
| 15:50:10 | **Completed**: 2399/2399 solves, no monitor events, no mocap loss, no trips; **final 0.3 cm / -2.0 deg** from the start |

| Segment | Box error mean / max [cm] | Heading max / at end [deg] |
|---|---|---|
| sides 1-4 | 1.9-2.2 / 3.3-4.1 | 4.3-5.7 |
| turns 1-4 | 0.7-1.0 / 2.3-3.2 | 5.9-6.6 / -0.0..-3.5 |
| holds 1-4 | 0.4-1.2 / 0.6-3.0 | 1.7-3.8 / -1.5..-2.6 |

- Whole run: **box error mean 1.4, max 4.1 cm; behind the clock <= 3.5 cm; off the shape <= 2.5 cm; heading <= 6.6 deg**;
  height -2.3..-0.1 cm, tilt <= 2.3 deg. (Figure 8 12-19: 1.8 / 4.3 cm, 9.3 deg; MuJoCo sim of this path: 1.0 / 4.0 cm.)
- Turns: box +85 / +90 / +86 / +87 deg at the end of the 20 s turns; **A +84..+86, B +83..+86 after the holds**; actual
  turn rates A 0.16-0.19, B 0.16-0.18 rad/s for commands 0.25-0.29. Robots stayed 1.05-1.07 m apart.
- All barriers >= 0.024 (A's hand-torso); hand workspaces >= 0.48 (A) / 0.72 (B). Commands smooth (<= 0.05 per step).
  Right wrist roll A 1.44, B 1.41 (limit 1.775). Solves median 63 ms, max 117 ms, 10 over 100 ms (the periodic spikes).
- Room: robots x -2.05..1.59, y -1.79..1.38, mocap age <= 25 ms.

Per-part tracking (15:50, t > 4 s):

| Hand | Palm reached vs commanded: position mean / 95% / max [cm] | Orientation mean / 95% / max [deg] |
|---|---|---|
| A left | 1.5 / 1.8 / 2.3 | 3.3 / 4.0 / 5.8 |
| A right | 1.5 / 1.8 / 3.1 | 4.2 / 5.2 / 7.1 |
| B left | 1.4 / 1.7 / 2.4 | 4.0 / 4.6 / 5.3 |
| B right | 1.5 / 1.8 / 3.0 | 3.0 / 4.2 / 5.3 |

Mostly a steady offset: every palm ~1 cm short of the command (toward the body) and ~1 cm low (the box weight); the same
on sides and in turns.

| Robot | Pelvis vs its slot (0.53 m from the box centre, facing it): mean / 95% / max [cm] | Heading vs box mean / max [deg] | Walking actual / command (forward, turn) |
|---|---|---|---|
| A | 2.2 / 4.1 / 5.1 (sideways offset -2.0) | 2.7 / 8.1 | 0.53, 0.58 |
| B | 3.1 / 4.9 / 6.1 (sideways offset +3.1) | 1.2 / 5.3 | 0.57, 0.59 |

The robots move at ~55% of the walking command (gantries free); the NMPC closes the loop on the box (1.4 cm mean).

Lessons: with free gantries, in-place formation turns of 90 deg in 20 s work on hardware; the 10 s holds let the
reference wait while the heading settles (each hold ends within ~2-3 deg). Earlier "robot A cannot turn in place" was
the gantry. Comparison of all rectangle runs: `hw_rect_all_runs_compared.png`; plot `hw_stage11_rect_left_hold_15-50_plot.png`.

Logs:
| Run | Coordinator log | Robot logs (g1_ctrl, A / B) | Coordinator output |
|---|---|---|---|
| 13:32 | `hw_stage11_rect_left_2026-12-21_13-32-58` (+ `_layout`, `_obstacles`) | `coop_2026-12-21_13-32-54_a`, `coop_2026-12-21_13-32-52_b` | `coop_hw_run_stage11_rect_left_2026-12-21_13-32-40.txt` |
| 15:10 | `hw_stage11_rect_left_2026-12-21_15-10-18` (+ `_layout`, `_obstacles`) | `coop_2026-12-21_15-10-14_a`, `coop_2026-12-21_15-10-12_b` | `coop_hw_run_stage11_rect_left_2026-12-21_15-10-08.txt` |
| 15:35 | `hw_stage11_rect_left_hold_2026-12-21_15-35-27` (+ `_layout`, `_obstacles`) | `coop_2026-12-21_15-35-23_a`, `coop_2026-12-21_15-35-22_b` | `coop_hw_run_stage11_rect_left_hold_2026-12-21_15-35-17.txt` |
| 15:50 | `hw_stage11_rect_left_hold_2026-12-21_15-50-10` (+ `_layout`, `_obstacles`) | `coop_2026-12-21_15-49-38_a`, `coop_2026-12-21_15-49-39_b` | `coop_hw_run_stage11_rect_left_hold_2026-12-21_15-49-32.txt` |

Robot terminals: `g1_ctrl_{a,b}_2026-12-21_13-23-*.txt` (13:32), `_14-53-*` (15:10), `_15-30-*` (15:35), `_15-45-*` (15:50).
Scenarios as run: `stage11_rect_left_13-32.yaml` (12 s turns), `stage11_rect_left_15-10.yaml` (20 s), `stage11_rect_left_hold_15-35.yaml`
and `stage11_rect_left_hold_15-50.yaml` (20 s + 10 s holds; identical). Reference sim
(right turns, same sizes and timing): `sim_stage11_rect_2026-12-21_13-05-01.csv.gz`.
Plots: `hw_stage11_rect_left_13-32_plot.png` (top view, tracking, roll, commands; `plot_trajectory_run.py`),
`hw_stage11_rect_left_13-32_detail_vs_sim.png` (box error vs the sim, along / across the path, heading, A's hand
barriers, solve time; `plot_vs_reference_run.py <run.csv> <reference.csv> <out.png> "<title>"`).
