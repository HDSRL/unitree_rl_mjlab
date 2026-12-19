# Hardware runs 2026-12-19: FIGURE 8 trajectory tracking, robots in line: level (14:53), with a banking roll (15:21) and with physical disturbances (15:31), all completed

First trajectory-tracking run on hardware. The box, taped to both robots' palms (the 2 kg box), carried once around a
figure 8, 2.9 m long (room x) by 1.0 m wide, 120 s per lap with a quintic time scaling (starts and ends at rest). The
box heading follows the path (swings +-125 deg and back), so the A->B axis stays along the path: **robot A leads
walking backward, robot B follows walking forward** the whole lap. No obstacles (no avoidance; area cleared).
The 8 starts at the tip of one lobe and lies on robot A's left: with A on the room +y side, toward room +x.
NMPC as on 12-18 (palm-orientation constraint, trace heading cost), command monitor at its defaults
(0.5 / 0.5 m/s, 0.6 rad/s per step). Code: the ellipse/eight `trajectory` scenario key in `CoopScenario`.

| Time | Result |
|---|---|
| 14:16, 14:33 | MuJoCo sims of stage10_eight (not hardware), both completed |
| 14:53:10 | **Completed**: 1299/1299 solves (median 63 ms, max 116 ms), 130 s, no monitor events, no trips. Start at room (-1.048, 0.213), yaw -91.3 deg; final 1.3 cm from the start. Grasp zeroing: largest palm 4.9 cm / 6.8 deg from nominal (limit 15 cm / 20 deg) |

Results (14:53, from `hw_stage10_eight_2026-12-19_14-53-10`):
- Box tracking (mocap): mean 1.8 cm, max 4.3 cm (t ~ 49 s); height error <= 2.1 cm; box tilt <= 4.1 deg.
- Heading error: mean 3.4 deg, max 9.3 deg at t ~ 34 s (first lobe, where the reference turns at only 0.13 rad/s,
  inside the real robots' ~0.2 rad/s turn dead zone). The NMPC compensated by commanding ~3x the reference turn
  rate (up to 0.38-0.46 rad/s); the heading recovered.
- Walking commands: A forward -0.30..0.00 (always backward), B 0.00..+0.30 (always forward): both reached the
  NMPC's 0.3 m/s bound briefly around t ~ 45-50 and 80 s (backward walking is slower than commanded); sideways
  -0.26..+0.27 m/s; turn -0.42..+0.46 rad/s. Smooth: largest change per 0.1 s step 0.02 m/s (forward), 0.04 m/s
  (sideways), 0.02 rad/s (turn), against monitor limits 0.5 / 0.5 / 0.6.
- After the lap the robots stood still with small leftover commands inside the dead zones (turn ~ -0.11 rad/s,
  sideways ~ +0.05 m/s; heading error ~ 2.5 deg that the robots cannot correct below the dead zone).
- Barriers: lowest 0.008 = hand-torso (type I) of A's left hand at t ~ 51 s (A's right hand 0.018): the box
  closes in on A, which leads walking backward and lags. The 5 cm margin (delI) of that barrier held. 36 s in total
  below 0.02.
- Joints (g1_ctrl logs, 27 DOF): smallest position margins A: left ankle roll 0.14 rad, B: left ankle roll 0.16 rad.
  A's right wrist roll 1.24..1.52 rad (limit 1.775: 0.26 rad margin, better than 12-18's 1.64).
- Mocap: all bodies tracked throughout (age <= 14 ms, nothing rejected). Room covered: box x -1.08..1.84,
  y -0.34..0.71 m; robots x -1.34..2.10, y -0.61..1.03 m.

Lessons: a smooth, time-parametrised path works on hardware with ~2 cm box tracking, including sustained backward
walking for A. Slow parts of the path sit in the walking/turn dead zones; the NMPC pushes through them with larger
commands (heading lags up to ~9 deg there). A faster lap (100 s) would put more of the path above the dead zones.

## 15:21: the same 8 with a BANKING ROLL (stage10_eight_bank)

Same path, timing and setup, plus `bank_deg: 15` in the trajectory: the box rolls about its A-B axis toward the inside
of each turn, roll = gain x reference heading rate (gain 6.3 deg per 0.1 rad/s), so the largest roll reference is
15 deg (far lobe, mid-lap), ~8 deg in the first lobe, 0 at rest and at the crossings. 15 instead of the requested 20:
the MuJoCo sim of 20 deg (15:12) took **A's right wrist roll to 1.65 rad** (limit 1.775; raising a robot's own LEFT
hand turns its right wrist roll toward the limit; in the far lobe the bank raises A's left hand). Start at room
(-1.215, 0.267), yaw -88.5 deg (mocap checks all ok). Grasp zeroing: largest palm 5.0 cm / 8.4 deg (limit 15 / 20).

| Time | Result |
|---|---|
| 15:12 | MuJoCo sim with bank_deg 20: completed, box roll -8.6..+15.7 deg, A's right wrist roll up to 1.65 -> 15 chosen |
| 15:21:37 | **Completed**: 1298/1298 solves, no monitor events, no trips; final 1.6 cm from the start. One mocap dropout (below) |

Results (15:21, `hw_stage10_eight_bank_2026-12-19_15-21-37`):
- **Box roll (mocap): -6.5..+13.7 deg** against the reference -8.3..+15.0 deg (max difference 3.8 deg); leans into
  each turn as planned.
- Box tracking mean 2.2 cm, max 6.0 cm (level run: 1.8 / 4.3); heading error mean 3.1, max 9.7 deg; height <= 2.3 cm.
- **A's right wrist roll 1.28..1.60 rad (margin 0.18 to 1.775; predicted ~1.65)**; B's 1.12..1.33. Palms <= 15.5 deg
  from the carry pose (constraint 25). Lowest barrier 0.016 (A's hand-torso).
- Commands: B's forward command at the 0.3 m/s bound around t ~ 45-55 and 75-85 s, B's sideways at +-0.3 in the far
  lobe; A forward -0.25..+0.07; turns -0.48..+0.45 rad/s; largest change per step <= 0.05. After the lap B kept a
  ~0.12 m/s forward command for ~30 s (the box moved only ~1.5 cm: B presses rather than walks).
- **Mocap dropout at t = 64.0 s**: G1_A lost for 92 ms at room (1.66, 0.87) (the far lobe's +x/+y edge; G1_A was also
  lost near (+1.5, +1.7) on 12-15). The coordinator held one cycle (ok = 5): **walking commands went to 0 for 0.1 s**
  (B forward 0.22 -> 0 -> 0.22, turns ~0.27 -> 0 -> 0.27). Recovered by itself. Start ~0.3 m further toward -x next
  time; an instant zero is the kind of command step that caused ankle trips before (a hold that keeps the last
  command, or a rate limit, would avoid it).
- Room covered: robots x -1.52..1.96, y -0.46..1.13 m.

Lessons: a visible ~14 deg banking roll on top of the 8 tracks well on hardware; the limiting factor is A's right wrist
roll (the carry pose sits ~0.4 rad from its limit), which the MuJoCo sim predicted (~0.05 rad high here).

## 15:31: the same level 8 (stage10_eight) with PHYSICAL DISTURBANCES by a person

Same scenario file as 14:53 (unchanged; no code change, mocap-loss hold still zeroes the commands). Start at room
(-1.206, 0.251), yaw -87.4 deg (mocap checks ok). Grasp zeroing: largest palm 4.8 cm / 6.9 deg.

| Time | Result |
|---|---|
| 15:31:55 | **Completed** despite the disturbances: 1295/1295 solves, no monitor stops, no trips, no mocap dropouts; final 1.3 cm from the start |

What the data shows (compared with the undisturbed 14:53 run on the same reference; hard pushes by hand, see the
note below):
- **t ~ 44-58 s: a long hold-back.** The box fell up to **31.5 cm behind** the reference along the path (peak 31.9 cm
  at t = 53 s, heading error down to -17 deg); A's forward command sat at its -0.30 m/s bound (walking backward as fast
  as allowed) for ~15 s and A's sideways command reached its 0.3 bound. Both of **A's hand-workspace barriers went
  negative (to ~-0.6)**: A's hands were forced outside their workspace ellipsoid around A's pelvis; A's hand-torso
  barriers dipped to -0.02 (hands ~4 cm into the 5 cm margin, ~1 cm short of the modelled torso sphere). After the
  release the box was back within 5 cm in ~3-4 s (t ~ 58).
- **t ~ 76-81 s: a sideways disturbance.** Box 10-12 cm to the right of travel, 13-17 cm in total, heading -17 deg;
  **A's left-hand workspace barrier down to -1.06** (t = 77.2 s; the lowest of the run). Recovered within ~3 s.
- Shorter events at t ~ 34 (6-9 cm, heading +11 deg), 41 (12 cm), 85 (10 cm), 92 (8 cm), 100 (8 cm) s.
- Overall: box error mean 5.2 cm (undisturbed 1.8), heading -17.4..+12.8 deg, height -4.7..0 cm, box roll
  -4.2..+2.0 deg, pitch -1.1..+4.6 deg.
- Commands: A forward -0.30..+0.01, sideways +-0.30, turn -0.58..+0.69 rad/s; B forward -0.06..+0.30, sideways
  +-0.30, turn -0.42..+0.50. Largest change per 0.1 s step: A sideways 0.19 m/s, A turn 0.24 rad/s (monitor limits
  0.5 / 0.6); B <= 0.06.
- **Solve time: 37 of 1295 solves over the 100 ms period**, mostly a block of 105-155 ms at t ~ 47-50 s (the hold-back,
  barriers violated: harder problems); max 154 ms. (Single spikes every ~5 s were also in the undisturbed run: a
  periodic load on the PC, 6 over 100 ms there.)
- Joints: A's right wrist roll 0.84..1.56 rad (margin 0.22), B's 1.16..1.40.

Lessons: the coordinator rejects sustained and sideways disturbances of the taped box / formation without a stop:
errors up to ~30 cm recover in ~3-4 s after release. The hand-workspace and hand-torso barriers of the leading
robot (A) are the ones that get violated: the state is forced outside the safe set and the 4-iteration NMPC steers
back (it cannot keep h >= 0 against a person). The solver slows to ~110-150 ms while barriers are violated.
Operator's note: the disturbances were deliberately **hard pushes** by hand (the large errors and barrier violations
are from the push strength, not from a controller fault). Exact push points / directions not recorded; the times above
are from the data.

Logs:
| Run | Coordinator log | Robot logs (g1_ctrl, A / B) | Coordinator output |
|---|---|---|---|
| 14:53 | `hw_stage10_eight_2026-12-19_14-53-10` (+ `_layout`, `_obstacles`) | `coop_2026-12-19_14-53-04_a`, `coop_2026-12-19_14-53-06_b` | `coop_hw_run_stage10_eight_2026-12-19_14-53-00.txt` |
| 15:21 | `hw_stage10_eight_bank_2026-12-19_15-21-37` (+ `_layout`, `_obstacles`) | `coop_2026-12-19_15-21-31_a`, `coop_2026-12-19_15-21-33_b` | `coop_hw_run_stage10_eight_bank_2026-12-19_15-21-28.txt` |
| 15:31 | `hw_stage10_eight_2026-12-19_15-31-55` (+ `_layout`, `_obstacles`) | `coop_2026-12-19_15-31-49_a`, `coop_2026-12-19_15-31-50_b` | `coop_hw_run_stage10_eight_2026-12-19_15-31-44.txt` |

Robot terminals: `g1_ctrl_{a,b}_2026-12-19_14-44-*.txt` (14:53), `g1_ctrl_{a,b}_2026-12-19_15-15-*.txt` (15:21 and 15:31).
Scenarios as run: `stage10_eight_14-53.yaml`, `stage10_eight_bank_15-21.yaml`. (15:31 used `stage10_eight` unchanged, = the 14:53 copy.)
Plots: `hw_stage10_eight_14-53_plot.png`, `hw_stage10_eight_bank_15-21_plot.png`, `hw_stage10_eight_disturb_15-31_plot.png`
(the latter two with a box-roll panel); disturbance detail `hw_stage10_eight_disturb_15-31_detail.png` (error vs the
undisturbed run, along / across the path, heading, A's hand barriers, solve time; `plot_disturbance_run.py <run.csv>
<undisturbed.csv> <out.png> "<title>"`). Overview plots (top view with the A-B line every 8 s, tracking, forward / sideways / turn
commands with the dead-zone bands), made with `plot_trajectory_run.py`:
`python3 plot_trajectory_run.py <coordinator log .csv> <out.png> "<title>"` (on the unzipped coordinator log).
(coop_* and velocity_* logs at 14:16-14:45 in log/deployment are the two sims and the robots' setup; velocity_* at
14:55 is after the run; coop_2026-12-19_15-12-38_* is the 20 deg banking sim.)
