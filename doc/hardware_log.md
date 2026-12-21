# G1 hardware log

A running record of every hardware session: which policy, what was on the robot, which
log file, what we saw, and what it changed. Newest first. Training-side history and the
sim test gates are in [hands_training.md](hands_training.md).

Logs live in `deploy/robots/g1/log/deployment/` and are named by start time. That folder
mixes hardware and sim runs, so every entry names its hardware log explicitly.

## How to compare runs

Use the same measurements for every entry, so sessions stay comparable.

```bash
# Which logs are from the robot? (hardware = HARDWARE in the source column)
python scripts/compare_hardware_runs.py list --since 2026-12-08

# Per-preset tracking, arm torques, shake, and trip margins for some runs
python scripts/compare_hardware_runs.py compare 2026-11-27_13-51-36 2026-12-08_19-47-01 --labels dummy 3finger

# Plots of one run (commands, IMU, joints, hand tracking)
python scripts/plot_deployment.py deploy/robots/g1/log/deployment/velocity_<time>.csv --source hardware
```

What the numbers mean:
- **Hardware or sim.** The robot reports joint torque (`tau_est`) in steps of 0.0625 Nm;
  MuJoCo's is continuous. About 40% of the torque values sit on that grid in a robot log,
  about 0% in a sim log (`q-grid` column).
- **Palm error.** The palm pose comes from forward kinematics of the logged joints plus the
  IMU roll and pitch, on the training model. So it is the error at the model's palm site,
  the point the policy tracks, not at the real hand. Median per hand over the hold.
- **Holds only.** A row counts once the glided target has reached the preset goal for 0.5 s.
  Presets are matched across logs by their goal position, so runs with the same presets
  compare one to one.
- **dx / dy / dz.** Signed mean error of both hands (+y = outward). A negative dz is sag.
- **Arm torque.** Mean |tau_est| per joint over the hold, both arms averaged. Extra mass on
  the hands shows up here first (shoulder pitch, shoulder yaw, wrist pitch).
- **Shake.** RMS of arm joint speed minus its 5-sample moving average, roughly the
  10-25 Hz band [rad/s]. The 25 Hz buzz of v2.1 / v2.2 shows up here.
- **Margins.** The largest use of each trip limit in `config.yaml` (Velocity, `safety`) over
  the whole log. 1.0 trips the robot to Passive.

## Entry template

```markdown
## YYYY-MM-DD: <policy>, <what is on the robot>
- Log(s): velocity_<time>.csv (<duration>, <standing / walking>). Policy: hands/<folder>.
- Setup: <hands, payload, gantry or free, anything unusual>.
- Result: <tracking vs a previous run, buzz, margins, falls or trips>.
- Caveats: <what the comparison cannot tell>.
- Next: <what this changes>.
```

## 2026-12-21 evening: a person walking around the held formation (stage12_person): monitor stop, sanity stop, A wrist trip

- Logs: `deploy/robots/g1/hw_runs/2026-12-21_person/` (README, plot). Person = Motive Obstacle_4 (renamed from Human_1),
  post of radius 0.40 m, tracked every step, no start check on the person.
- 17:31: six approaches; the person moved at 0.2-0.65 m/s (planned <= 0.1; robots retreat <= ~0.16), reaching 0.60 m
  from the box and 0.55 m behind robot A on the A-B line; barriers down to -0.19 / -0.29. A's forward command then
  flipped between +0.3 and -0.3 -> command monitor stopped the run (robots stood, no trips). **Robot A's right wrist
  roll reached 1.755 rad (0.02 from its trip limit)** during the 80 s approach.
- Findings: approach slower than the robots can retreat and not directly behind a robot; next try with r 0.60.
- r 0.60 (sphere centre 0.77 m, below the box): 17:40 stopped after 16 s by the coordinator's hand sanity check (B's
  palm target 1.0002 m > 1.0 m after the NMPC lifted the box +6 cm); 17:46 ran 99 s, then a fast approach (0.35 m/s)
  made the NMPC lift (+7 cm) and roll (+13 deg in 0.6 s) the box -> **robot A right wrist roll 1.776 rad: SAFETY trip,
  both Passive**. Two NO STARTs: Obstacle_4 not tracked at RB + A (person tracked only ~58 % of the time).
- Findings: keep the person's sphere at or above the box height (or bound box roll/pitch), approach <= 0.1 m/s, fix the
  person's rigid body tracking; the 1.0 m hand sanity limit is tighter than the monitor's 1.10 m palm height.

## 2026-12-21: rectangle 2.0 x 2.5 m, robots in line, turning in place at the corners: completed at 15:50 (1.4 cm mean) once robot A's gantry was freed

- Logs: `deploy/robots/g1/hw_runs/2026-12-21_rectangle/` (README and plots there). Scenario `stage11_rect_left`
  (`stage11_rect` mirrored for a start at the room's +y end: B leads walking backward, left turns); sides 0.15 m/s
  peak, 90 deg turns in 12 s (0.25 rad/s peak). No obstacles, monitors at defaults.
- 13:32: all four sides and three turns completed, box back at the start (1.4 cm); then a mocap safety stop at
  t = 152.5 s (G1_B lost 3 cycles at room (-1.85, 1.22)) at the start of the last turn. No trips.
- Tracking: sides 1-2 mean 2-5 cm; sides 3-4 up to 40 / 55 cm behind along the path (across <= 8.6 cm); heading up to
  28.5 deg in the turns. Cause: robot A turned at only 0.14-0.19 rad/s (commanded 0.51-0.59) and lagged 25-45 deg per
  turn; the hands turned the box against A's body (A's hand-workspace barrier down to -4.8), and turn 2 left the robots
  9 cm closer, so A's hand-torso constraint held A's speed down on sides 3-4. Real walking ~45% of the command.
- 15:10 (20 s turns): completed but turns 3-4 only +51 / +64 deg, heading up to 50 deg, ended 12 cm / -27 deg off.
- 15:35 (20 s turns + a 10 s hold after each, `stage11_rect_left_hold`): A barely turned even with the holds
  (+47 / +43 / +39 deg), ended 25 cm off: **the operator found robot A's gantry pulling it**. 15:41: B to Passive in
  Velocity with the shared stop, no trip logged (most likely L2 + B while fixing the gantry).
- **15:50 (same, gantry fixed): completed, box error mean 1.4 / max 4.1 cm, heading <= 6.6 deg, final 0.3 cm / -2 deg**;
  every turn +85..+90 deg with both robots turning 0.16-0.19 rad/s; all barriers >= 0.024; no monitor events or trips.
  Per part: palms 1.5 cm / 3-4 deg from their commands (steady ~1 cm short and low); pelvises 2-3 cm mean from
  their slots next to the box; robots move at ~55% of the walking command.
- Findings: formation turns in place work on hardware (90 deg in 20 s plus a 10 s hold) when the gantries follow
  freely; the 13:32 / 15:10 lag attributed to robot A's turning was most likely the gantry. Check gantry slack and
  rope twist before runs with in-place turns.

## 2026-12-19: figure 8 trajectory tracking, robots in line (A walking backward): completed, level, with a banking roll, and with disturbances

- Logs: `deploy/robots/g1/hw_runs/2026-12-19_figure_eight/` (README and plot there). Scenario `stage10_eight`: the box
  carried once around a figure 8, 2.9 x 1.0 m (long along room x, toward +x from the start), 120 s lap, heading along
  the path (+-125 deg), so A leads walking backward and B follows forward. No obstacles. Monitor at defaults.
- 14:53: **completed**, 1299/1299 solves, no monitor events or trips, final 1.3 cm from the start. Box tracking mean
  1.8 cm, max 4.3 cm; heading error mean 3.4 deg, max 9.3 deg (first lobe, reference turn 0.13 rad/s inside the
  ~0.2 rad/s turn dead zone; the NMPC commanded ~3x that). Commands smooth (<= 0.04 per 0.1 s step); A's backward
  and B's forward command touched the 0.3 m/s bound briefly. Lowest barrier: A's hand-torso (0.008, margin held).
  A's right wrist roll <= 1.52 rad (0.26 from its limit).
- Findings: time-parametrised paths track to ~2 cm on hardware, including ~2 min of backward walking. Slow path
  sections fall in the walking / turn dead zones (heading lag there); a 100 s lap would reduce that.
- 15:21, `stage10_eight_bank` (same 8, box banking into the turns, `bank_deg: 15`): **completed**, 1298/1298 solves,
  box roll -6.5..+13.7 deg (reference -8.3..+15), tracking mean 2.2 / max 6.0 cm. A's right wrist roll peaked at
  1.60 rad (0.18 from its limit; the 20 deg sim reached 1.65, hence 15). One 92 ms mocap dropout of G1_A at room
  (1.66, 0.87) -> one held cycle: walking commands 0 for 0.1 s (an abrupt step; recovered).
- 15:31, `stage10_eight` with hard pushes by hand: **completed**, no stops or trips. A ~15 s hold-back
  (t ~ 44-58 s) put the box up to 31.5 cm behind the reference (A at its -0.3 m/s backward bound); a sideways
  disturbance at t ~ 77 s, 13-17 cm, heading -17 deg. Recovery to < 5 cm in ~3-4 s after release. A's hand-workspace
  barriers went negative (to -1.06) and its hand-torso barriers to -0.02 (hands ~4 cm into the 5 cm margin); 37
  solves over 100 ms (up to 154 ms) while barriers were violated.
- Findings: a robot raising its own left hand turns its right wrist roll toward the 1.775 limit; the MuJoCo sim
  predicts that wrist within ~0.05 rad. The +x/+y corner near (1.6, 0.9)-(1.5, 1.7) is at the edge of G1_A tracking.

## 2026-12-18 late afternoon: moving obstacle (Obstacle_3 moved by hand during the run): completed when moved slowly

- Logs: `deploy/robots/g1/hw_runs/2026-12-18_moving_obstacle/` (README there). stage9_here as at 13:28 (three
  obstacles, palm constraint, turn step 0.7); obstacles tracked every step.
- 13:58: Obstacle_3 pushed 14 cm toward the formation in ~0.6 s (~0.25 m/s): barriers -0.41, an abrupt correction,
  and A's right wrist roll 1.35 -> 1.76 rad hit its 1.775 safety limit -> both Passive. (The start that run used
  had Obstacle_4 between the box and A: not recommended.)
- 14:05 (back near the 13:28 start): Obstacle_3 moved slowly, up to 22 cm (peak ~16 cm/s): **completed**, 1114/1114
  solves, no monitor events, final 9 cm / -102 deg, bodies >= 37 cm from the bars. A's right wrist roll peaked at
  1.64 rad (0.14 rad from its limit).
- Findings: tracked obstacles moved slowly are handled; fast pushes need obstacle-velocity prediction in the NMPC.
  A's right wrist roll sits only ~0.4 rad from its safety limit in the carry pose: the arm joint that limits sudden
  corrections.

## 2026-12-18 afternoon: three obstacles (two low bars + a post): stopped at 12:51, completed at 13:28 with the palm constraint

- Logs: `deploy/robots/g1/hw_runs/2026-12-18_three_obstacles/` (README there). Obstacle_4 lowered to axis 0.98 m and
  Obstacle_3 at 1.01 m: both too low to duck under (inflated to r 0.25); a new vertical post Obstacle_2 (top 0.58 m,
  below the box). Scenario `stage9_here` (robots' actual start: Obstacle_4 on A's walking line).
- 12:51: stopped at t = 38.6 s by the command monitor (A's palm 35-36 deg): A's body barrier kept A >= 38 cm from
  Obstacle_4 and the NMPC turned A ~45 deg away to get around it while the box kept its heading -> palm twist. No
  contact, no trip.
- NMPC palm-orientation constraint added (each palm <= 25 deg from the carry pose relative to its robot, d268550): the
  NMPC can no longer plan the palm twists the monitor stops. 13:28 stage9_here (re-measured start; turn-step monitor
  limit 0.7, not needed: largest turn change 0.43): **completed**, 1110/1110 solves, no monitor events, final 12 cm /
  -105 deg; swerve around Obstacle_4 with A and the box turning together (box <= 61 cm behind, 42 deg off the
  reference); no contact (bars moved <= 1 cm; bodies >= 38 cm from both bars).
- Sim findings of the afternoon: a low bar centred between the robots has no reactive way past (blocked -> turn ->
  palm-twist stop); a bar the box ducks under + a blended -90 deg turn deadlocks (the trailing robot meets the bar's
  end); a bar at box height makes the payload barrier's up/down push flip (box shake, 20 deg tilt); inflating a
  bar's radius changes duck into swerve. Reactive passing works best with each bar either clearly above the box
  (duck, straight) or clearly beside the path (dodge).

## 2026-12-18: two hanging bars repeated with Obstacle_3 inflated: completed, no contact

- Logs: `deploy/robots/g1/hw_runs/2026-12-18_two_bars_inflated/` (README there); calibration
  `calibration/mocap_2026-12-18/`.
- Mocap recalibrated: G1_A re-created after a marker came off (torso_offset_a: average of the two feet, which
  disagreed by 3.8 deg: heading +-2 deg, accepted); payload_offset (box markers moved; 0.3 cm / 1.2 deg change).
- 11:48, standing in Velocity: A tripped (right ankle pitch 46.8 > 45 Nm) after a forward stick flick to 0.8 m/s
  for ~0.2 s; shared stop. Third ankle trip from an abrupt walking-command change (11-06 stick drop, 12-17 monitor
  hold, today a flick): a rate limit on the walking command in g1_ctrl would cover all three.
- 11:58, `stage8_two_bars` (75 s walk, goal heading -90 deg) with **Obstacle_3's radius 0.25 m in the scenario**
  (real 0.125): **completed**, 1009/1009 solves, no monitor events. Obstacle_3 moved at most 0.8 cm (12-17: 6.3 cm):
  no contact (confirmed by the operator). B's body >= 36 cm from it (12-17: 26), palms >= 22 cm (9). Final 7 cm from the goal, heading
  -103 deg. Inflating an obstacle's radius in the scenario is a per-obstacle margin without a solver change.

## 2026-12-17 evening: two hanging bars, box turned -90 deg at the goal (completed, B's arm brushed a bar)

- Logs: `deploy/robots/g1/hw_runs/2026-12-17_two_bars/` (README there). Scenario `stage8_two_bars`: straight timed
  reference to a goal 3.12 m along and 0.9 m to B's side, heading -90 deg at the goal; Obstacle_4 over the path
  (duck), Obstacle_3 on B's side at box / forearm height (axis 1.015 m). First hardware use of the trace heading
  cost (0dc7059).
- 19:20 and 19:35 (42 s walk, peak 0.145 m/s, about the robots' real sideways speed): the box fell 0.3-0.4 m and
  ~20 deg behind; to catch up the NMPC turned A the other way (diagonal walking, 0.3 + 0.3 m/s caps) and A's palm
  twisted 35-37 deg -> command-monitor stop at t ~ 30 s. At 19:20 the hold zeroed A's walking command at once and
  A's left ankle pitch hit 48.2 Nm (> 45) -> A Passive -> both Passive (shared stop). The sim did not show this:
  sim robots follow turn and speed commands, the real ones turn little below ~0.2 rad/s.
- 19:31 / 19:32: NO START: a 3.8 deg different start heading moves a bar 2.2 m away by ~16 cm in the scenario
  frame. Re-measured from the start.
- 19:53 (walk slowed to 75 s, peak 0.08 m/s): **completed**, goal within 6 cm, no monitor events. But B's arm
  touched Obstacle_3 at t ~ 58 s while passing its end (bar pushed up to 6 cm): the palm points stayed >= 17 cm
  away (hand barrier >= +0.013); the elbows and upper arms are not in the NMPC model.
- Next: arm clearance (larger hand radius rhoH, or elbow points in the barriers); a gentle hold (ramp the walking
  command to zero on a monitor stop) so a stop cannot trip an ankle.

## 2026-12-17: box ducked under a hanging bar and back by the CBFs alone (after a detour on 12-16)

- Logs: `deploy/robots/g1/hw_runs/2026-12-17_bar_duck/` (README there). The stage-6 cylinder (r 0.125 m,
  0.61 m long) hung horizontally along the walk, between the robots; Motive body Obstacle_3 (markers on its
  +x end). The coordinator turns the bar into 6 spheres along its axis in the existing obstacle slots (no solver
  change), rebuilt every step from the bar's mocap pose. Scenario `stage7_duck_hw`: box raised to 0.90 m,
  carried 0.90 m past the bar's far end and back; the reference stays at 0.90 m.
- 12-16 20:28, bar axis 1.12 m: too low to duck under (box palm plane <= 0.67 m needed, hands reach ~0.73).
  Blocked, the timed reference ran ~1.7 m ahead, and the NMPC turned the formation ~100 deg and walked the
  robots around the bar's ends (B 0.39 m from the far end at shoulder height; base barrier -0.067). The grasp
  monitor stopped it at a 20 deg palm twist. Reproduced in sim at 1.127 / 1.14 m (a 180 deg turn around the
  bar, then back). After RB+Y robot A, leaning 7 deg in the stretched pose, tipped to 15 deg in 0.2 s with no
  command change -> tilt trip, both Passive (likely a disturbance while unstrapping).
- 12-17 17:48, bar axis 1.27 m (bottom 1.145): **completed**. Box ducked 0.87 -> 0.795 m under the bar on the
  way out and back, box top >= 7.1 cm under the bar (box to bar surface >= 8.2 cm), heading within 4.6 deg,
  goal at room x ~2.08 (mocap clean), back within 1 cm; 859/859 solves, 6 > 100 ms; barriers >= -0.019.
  (17:45 NO START: bar 24 cm farther along than expected; scenario matched to the start.)
- Findings: the duck works in a narrow window of bar heights (axis ~1.19-1.30 m with the current hand limits);
  below it the formation detours around the obstacle, because heading and sideways position are only costs and
  the timed reference keeps pulling. Next: heading monitor (stop when the box yaw is > ~20 deg from the
  reference), time-paused reference, then (optional) a larger downward hand workspace for lower bars.

## 2026-12-16 evening: box carried over 2 x 2 cylinders and back by the CBFs alone (third try)

- Logs: `deploy/robots/g1/hw_runs/2026-12-16_obstacles_over_cylinders/` (README there). Scenario
  `stage6_over_back`: box lowered to 0.80 m, 1.30 m to room +x over four cylinders (r 0.125 m), 5 s pause,
  back. The reference stays at 0.80 m while walking, so any lift is the barriers' reaction. Obstacles from
  mocap (Motive Obstacle_1..4, latched at the start). NMPC as in 52eda5f, policy v2.5, heavier box.
- 18:09 shadow: NO START, Obstacle_1/2 swapped in Motive (the start check caught it). Renamed; 18:16 clean.
- 18:20 run, tops 0.90: stalled over the first pair (box 0.76 of 1.30 m, box palm plane max 0.92 m). The
  payload barrier (II) and B's right-hand barrier (III) held at 0: B's palm point 5.9 cm from Obstacle_2's
  top edge; hand workspace barrier down to -0.51, 121 solves > 100 ms (max 176). No contact, returned home.
- 18:33 run, platform moved ~6 cm toward A: the same stall (0.72 m), now on A's left palm (5.9 cm from
  Obstacle_1); strain lower (workspace -0.19, 8 slow solves). Moving the platform sideways moves the problem
  from one hand to the other; the box height does not change.
- Cause: on hardware the box sits ~5 cm lower relative to the palms than in the model (the zeroing shows
  palms ~4 cm above nominal on the box), so 0.90 m tops needed palms at ~1.0 m, beyond the hand workspace
  (~0.97). Lowering the barrier margins would leave 0-2 cm real clearance (not done).
- Fix: cylinders lowered ~4-5 cm, and their heights now come from mocap (top = marker z -
  `obstacle_marker_above_top_m` 0.02, start refused if a top is > 5 cm from the scenario's; position limit
  relaxed to 15 cm). 18:48 shadow clean, tops 0.845-0.855.
- 18:50 run: **completed**. Box over both pairs to 1.32 m and back, lifted 0.80 -> 0.91 m by the barriers
  (reference 0.80), down to 0.80 after the cylinders. Box bottom >= 2.9 cm above the tops, palm points
  >= 6.4 cm from the cylinders, barriers >= -0.027 (II), +0.004 (III), -0.027 (workspace). Box up to 37 cm
  behind the timed reference while lifting, then caught up; 4 solves > 100 ms (max 109); final box 2.6 cm
  from the goal (height 0.83 vs 0.85: the usual posture-cost offset).
- 19:16 run, `stage6_over_tilt` (no shadow): B's pair lowered to 0.71, A's pair 0.865. **Completed** to
  1.33 m and back. The box tilted A's end up by at most 3.8 deg (level run: -2 deg) but was mostly lifted
  level: B's end rose 9 cm it did not need. The tall cylinders sit under the inner half of A's side, where a
  tilt about the box centre barely raises the box, and tilting about B's end would put A's hands beyond reach;
  lifting is cheaper for the NMPC. A's right hand workspace barrier -0.35, 19 solves > 100 ms (max 123), box
  >= 5.0 cm above the tops. A larger tilt needs the tall cylinders under A's end or a lower orientation weight.
- Next: time-paused reference (wait when blocked) before taller obstacles; larger vertical hand workspace
  and hand sphere (rhoH) if 0.90 m tops are needed; sim and safety suite for the mocap-height code
  (not yet run: the robots were up).

## 2026-12-15 afternoon: heavier box (vibration gone), L-shaped walk, walk-turn-walk: all completed

- Logs: `deploy/robots/g1/hw_runs/2026-12-15_afternoon_heavy_L_turn/` (README there). Solver back to
  wduHand 0.05 (regenerated; same results as the 12-11 solver within 2e-5 over a 34 s ideal run).
- Heavier box, `stage3_motion` (17:45): first try refused (NO START, robot A's palm 5.2 cm vertically from
  its nominal grasp: the heavier box sits lower on its rubber palms, arm sag up 0.3-0.5 cm), start limit
  relaxed to 10 cm (`grasp_monitor: {start_z_m: 0.1}`). Then the full 130 s, no monitor event. Arm shake in
  the holds 0.05-0.10 rad/s (16:12 with 1.5 kg: 0.33-0.45), hand command reversals 5-31 % (59-74 %),
  box rock ratio (mocap tilt / palm tilt) 0.5-0.7 (1.3): the heavier box sits firmly and the box-pitch
  loop stays stable, which supports the rocking explanation of the morning entry. Lift / roll / pitch
  ~2/3 of the reference as before. Walking (1 m / 2 m at 0.16-0.19 m/s) still outran the robots: command
  at the 0.30 cap 45-66 %, box 16.5 cm ahead, workspace barrier touched 0, headings drifted up to 25-30 deg.
- `stage4_L` (new): 3 m to room +x then 2 m to room -y (18:07): stopped safely at 54.5 s, mocap lost G1_A
  at room (+1.46, +1.7) (outside the cameras' coverage, the far +x/+y corner). Shortened to 2 m in 50 s and
  1 m in 40 s (peaks 0.075 / 0.047 m/s), start at room x ~ -1.4 (18:19): completed, box within 1.7 cm of the
  goal, commands never at a cap (max sideways 0.26, fore-aft 0.16), box <= 1.9 cm ahead of the bases,
  headings within 7 deg, arm shake <= 0.08, workspace barrier >= 0.80. Robot B walked backward with the
  box without trouble. Slow walking removes the walking problem of 12-13.
- `stage5_turn` (new): 2 m to room +x, turn the formation -90 deg about the box center in 20 s, 1 m sideways
  in the new orientation (18:33): completed 135 s, no monitor event; box yaw lagged the reference by up to
  10 deg in the turn and ended within 1 deg; robots 1.06-1.11 m apart throughout; final box within 2 cm.
- Finding, turning: the NMPC commanded 0.41-0.45 rad/s in the turn (sim needed 0.27) and the robots turned
  at 0.21-0.29 rad/s (gyro). On 12-13 / 12-15 morning, 0.1-0.2 rad/s produced almost no turn. So the real
  robots' turn dead zone is ~0.2 rad/s (not the policy's 0.1), and above it they turn at about half the
  command; small heading corrections never get through, which explains the heading drift of the long walks.
- Next: keep walking references slow (<= ~0.1 m/s peak) or make the reference wait for the robots;
  mocap coverage at the room's far corners; firm grasp on robot A's side (or `payload_estimate: palms`).

## 2026-12-15: two G1s, stage3_motion after the camera upgrade: OPEN ISSUE, robot A's hands vibrate

- Logs: `deploy/robots/g1/hw_runs/2026-12-15_motion_vibration/` (README there), RUN 16:12:31 and 16:39:24.
- Setup: 9 mocap cameras, Motive recalibrated, rigid bodies re-created (markers removed by a labmate),
  all three offsets recalibrated (`calibration/mocap_2026-12-15/`: both robots' feet 2.6-2.9 deg apart,
  averages used; box corners 9 mm apart in height, so the new ground plane may be ~1 deg off level).
  `stage3_motion` made bigger: up 5 / down 10 cm, roll +-15 deg, pitch +-15 deg; walk 1 m / 2 m / home.
  Sim (same file and layout): clean, ~2/3 of the lift / roll / pitch, walk within 1 cm, hand command
  reversals ~3 %.
- Mocap is fixed: 0 poses rejected, oldest pose 16 ms, robot A's heading vs its IMU 0.4-1.0 deg RMS
  (12-13: 30 rejected, up to 2.4 deg).
- 16:12 (wduHand 0.05): lift / roll fine. From the pitch on, the hand commands flip direction every
  0.1 s step (5.0 Hz, half the NMPC rate) and the arms follow at 5 Hz: reversals 12 % in pitch, 59-74 %
  in the holds after walking (sim 0 %), hand command steps 1.5-2.2 cm; arm shake up to 0.45 (A) /
  0.41 (B) rad/s. Walking as on 12-13: sideways command at the 0.30 cap 58 % of the walk back, box 10 cm
  ahead of the bases, robot A's workspace barrier -0.13. L2 + B at 109.4 s.
- 16:39, test: hand input-rate weight wduHand 0.05 -> 0.5 (regenerated solver). Worse: from 16 s
  (lowering) robot A's hand height commands alternated 0.82 <-> 0.91 m while robot B's stayed steady
  (0.3-0.5 cm steps, no barrier active); the box pitch swung 0 <-> +10 deg. Command monitor refused an
  8.4 cm palm step at 19.3 s, L2 + B. Reverted (solver and parameter back to 0.05).
- Finding: both robots' hands follow their commands within a step (change ratio 0.99-1.11), so the
  hands are not slow. But the box tilts more than the palms move it: mocap box pitch swing / pitch from
  the palms = 0.95 when calm, 1.4-1.6 while oscillating. The box rocks in the straps on robot A's rubber
  dummy palms and pivots about robot B's end (Dex grippers hold it firmly); the NMPC (rigid grasp model)
  sees the exaggerated tilt and corrects too hard: a loop gain > 1 through robot A's hands. A higher
  input-rate weight adds inertia to that loop and made it unstable earlier.
- Next: `payload_estimate: palms` (box pose from the four palms, rigid by construction, so the strap
  rocking stays out of the feedback; box mocap and grasp monitor still watch the real box), sim, then
  hardware ending before the walk. Walking still needs the reference not to outrun the robots
  (2026-12-13 entry).

## 2026-12-13 evening: two G1s, coop NMPC moving the box (stage3_motion), 1 m / 2 m sideways walk: stopped

- Logs: `deploy/robots/g1/hw_runs/2026-12-13_hold_and_motion/` (README there), RUN 17:56:19. Plots:
  `scripts/plot_coop_nmpc.py` (run report) and `scripts/plot_coop_walking.py --from 60` (new: walking
  diagnostics, coordinator log lined up with both g1_ctrl logs).
- Setup: as at 17:33 below, the scenario's walk made longer: 1 m to room +x in 12 s, hold 5 s, 2 m back in
  20 s (reference peaks 0.16 / 0.19 m/s), hold 5 s, home. Sim (same file and layout): clean, box within 1 cm
  of each goal.
- Result: lift / roll / pitch as before; during the walk the robots fell behind, robot A started to
  vibrate in the hold at -1 m, operator stopped both with L2 + B at t = 106.4 s (shared stop: both Passive).
  - Sideways walking: the NMPC asked for its cap, 0.30 m/s, 40-57 % of the time; the robots averaged
    0.12-0.13 m/s (sim policy is faster). The box lagged the reference by up to 11 cm.
  - Turning: the robots did not follow turn commands. Robot B got -0.20 rad/s for the whole 5 s hold at
    +1 m, gyro -0.005 rad/s; while walking sideways the headings drifted (B +7..+18 deg, A -13 deg; mocap
    and IMU agree, so real), partly against the command.
  - With the bases at their cap in the model, the NMPC reached with the arms (cost: box error Qo 40 vs
    hand posture Qh 5): the box ran 10-15 cm ahead of both bases on the 2 m walk back. Robot A's turn
    (-13 deg) with its hands on the box swung them ~7 cm sideways in its pelvis frame: hand workspace
    barrier (h52/h53) down to -0.5 from t = 92.8 s; hand-torso barrier ~0. The command monitor did not
    trip (palms inside its box).
  - Oscillation: hand commands at the gait frequency (1.67 Hz) and step-to-step reversals on 31-37 % of
    steps (sim 5 %, the 0.3 m run 12 %); robot A's arm shake rose to 0.4-0.5 rad/s at the end (robot B ~0.13).
  - Mocap: box clean (0 rejected, follows the palms). Robot A's torso: 30 poses rejected at room x ~ +1 and
    -1, heading jumps up to 9.6 deg vs its IMU in the hold at -1 m (robot B ~0.6 deg): adds to the
    oscillation there.
  - Solver: 1060/1060 used (4 fixed iterations), median 61 ms, max 134 ms. With fixed iterations, a step
    with a barrier already violated still sends the unconverged plan; a converged solve would likely have
    failed and held the robots.
- Caveats: the sim does not show the slow sideways walking or the missing turn response, so it passed.
- Next: keep the reference from running ahead of the robots (time-paused reference, or slower segments,
  or the NMPC's sideways cap at what the robots achieve); a barrier monitor (hold when a measured barrier
  is < 0); find why the robots do not turn (Velocity-mode turn test, with and without box and gantry);
  robot A's torso markers at the room's ends. Until then: short walks (+-0.3 m) only.

## 2026-12-13 evening: two G1s, coop NMPC moving the box (stage3_motion), 0.3 m sideways: completed

- Logs: `hw_runs/2026-12-13_hold_and_motion/` RUN 16:44:11 and 17:33:12. Scenario `stage3_motion`
  (version with 0.3 m): settle, up 3 cm / down 6 cm, roll +-5 deg, pitch +-5 deg, 0.3 m sideways and back,
  hold; 100 s. Sim (same layout, sim_robots from the 16:21 run): reaches ~2/3 of the lift / roll / pitch
  amplitudes (hand posture cost), sideways fully.
- 16:44 (5 box markers): lift / roll / pitch fine. On the sideways walk the box mocap degraded: pose jumps
  up to 7.5 cm per 0.1 s (palms 2.8 cm), 185 poses rejected, grasp monitor pauses, then NO GOOD MEASUREMENT
  at 86.8 s: robots stood and held (correct). The noisy box pose went straight into the hand commands:
  hand command jitter 3-5x the sim's, visible arm vibration while walking.
- Two markers added low on the box's +x side (7 in all) and `payload_offset` recalibrated
  (calibration/mocap_2026-12-13, calib_17-22-14: Motive's pivot moved 6.3 cm).
- 17:33: completed, 999/999 solves, no monitor event. Box mocap clean (0 rejected, within 0.4 cm of the
  palms while walking), hand command jitter halved (0.22-0.27 cm, sim 0.13), arm shake 0.05-0.08
  (sim 0.03). Tracking: up / down 0.857 / 0.825 m (sim 0.869 / 0.830), roll +1.6 / -2.2 deg (sim +-3.4),
  pitch +3.1 / -2.4 deg (sim +-3.6), sideways 29.3 cm of 30. The box sat ~1 cm low throughout: the grasp
  zeroing again measured the palms ~3 cm above nominal, so it is real geometry, not the calibration.
- Caveats: the weaker roll may be the policy's ~1 cm tracking error on ~1 cm hand moves (not checked).
- Next: longer walks (above).

## 2026-12-13 afternoon: two G1s, first real coop NMPC hold, box strapped (stage2_hold)

- Logs: `hw_runs/2026-12-13_hold_and_motion/`, RUN 16:21:14 (30 s). Fixed 4 IPOPT iterations per solve
  (commit 4a1d3c6; sim 63 ms, safety suite 7/7). Gantries, box strapped.
- Result: clean. 300/300 solves, median 61 ms, max 78 ms; no monitor event, no SAFETY line; bases moved
  < 1 cm; smallest barrier +0.029 (hand-torso). Zeroing: grasp 4.6 cm / 5.8 deg from nominal, policy
  error 1.1 cm / 3.0 deg.
- The box rose 0.817 -> 0.837 m (goal 0.85) and tilted ~2.4 deg: the measured grasp puts the palms
  2.4-3.7 cm higher on the box than nominal, and the hand posture cost (Qh 5, each hand to its carry pose
  in its pelvis frame) trades against the box cost (Qo 40): box error ~ -(mean hand offset)/3 = -1.3 cm;
  the per-hand differences tilt it. Sim gz_lift_off shows the same law (-1.0 cm for a 3 cm lift).
- Next: motion tests (above). Later: centre the posture cost on the measured grasp (formulation).

## 2026-12-13: two G1s, coop NMPC in SHADOW, box strapped (stage2_hold)

- Logs (copied, gzipped, to `deploy/robots/g1/hw_runs/2026-12-13_shadow_hold/`): coordinator
  `hw_stage2_hold_shadow_2026-12-13_15-06-15.csv` (30 s RUN, 299 steps) and its terminal output;
  robots `coop_2026-12-13_15-05-24_a.csv`, `coop_2026-12-13_15-05-29_b.csv` (B trimmed to its
  first 120 s; it stayed in DONE until 15:20). Branch `Prof_MPC_Claude`, commit c5a46f2.
  Report: `python scripts/plot_coop_nmpc.py <coordinator csv>`.
- Setup: both robots in gantries, box strapped to the four palms, mocap recalibrated the same
  day (`calibration/mocap_2026-12-13/`). `coop_hw_shadow.sh stage2_hold`: the NMPC runs and logs,
  the robots only hold (zero walking, hands at the pose taken at RB + A).
- Result: clean. 299/299 solves converged (2-3 IPOPT iterations, median 52 ms, 5 steps over
  100 ms, max 123 ms); no monitor stop, no SAFETY line; mocap age <= 15 ms, 0 rejected poses;
  robots and box still to < 3 mm, hands to < 1 mm (hold freeze works). Grasp zeroing: worst palm
  5.2 cm / 8.6 deg from nominal, policy error 1.1 cm / 3.3 deg. First shadow command within
  0.3 cm / 0.7 deg of the held palms. Smallest barrier +0.041 (hand-torso).
- Would-be commands (not sent): robot A wz = -0.18 rad/s the whole run (above the 0.1 dead zone;
  A is 7 deg off the box heading, B 3 deg); box reference ramps from the taped 0.816 m to the
  scenario's 0.85 m over 10 s (hands +3.4 cm). In a real run A would turn a few degrees and the
  box would rise 3.4 cm.
- First try: only robot A pressed RB + X, so the coordinator stayed in WAIT and ignored RB + A
  (correct). End of session: L2 + B on robot B at 15:20:06, robot A followed (shared stop).
- Caveats: in shadow the state never changes, so only the first ~1 s of commands is what a
  real run would send. Whether the 5 deg common box yaw is real or payload calibration is open.
- Next: fixed 5 IPOPT iterations per solve (constant timing, debugging), test in sim; then the
  real hold (step e).

## 2026-12-09: two G1s, shared stop (first two-robot hardware run)

- Logs: `velocity_2026-12-09_16-39-07_a.csv` (305 s, 12% walking, up to 0.33 m/s) and
  `velocity_2026-12-09_16-39-29_b.csv` (283 s, 9% walking, up to 0.47 m/s). Policy:
  `hands/v25_27dof` on both. Branch `Prof_MPC_Claude`.
- Setup: two G1s, one PC, one USB-Ethernet adapter per robot, each in its own network
  namespace (`deploy/robots/g1/scripts/two_g1_hw_netns.sh up <adapter_a> <adapter_b>`, renamed
  `eth_g1a` / `eth_g1b` inside). One `g1_ctrl --robot a|b` per robot
  (`run_g1_ctrl.sh a eth_g1a`), each robot driven by its own remote.
- Shared stop (`deploy/include/FSM/MultiRobotStop.h`): L2 + B on either remote, a safety trip,
  lost LowState, Ctrl+C or a dead `g1_ctrl` puts both robots in Passive. Sim-verified before
  the run (both robots follow within 0-1 ms). There is no Unitree emergency stop, so L2 + B is
  the stop; a killed `g1_ctrl` makes its own robot go limp.
- Result: the stop worked on the robots (operator check; the FixStand tests leave no CSV). The
  two Velocity logs end 1 ms apart: one robot went to Passive and the other followed at once.
- Issues found on the way, now guarded in the scripts:
  - `run_g1_ctrl.sh` needs the name inside the namespace (`eth_g1a`), not the adapter's own name.
  - `g1_ctrl` started under `sudo` runs as root and could not open the shared block made by the
    other `g1_ctrl` (`fs.protected_regular`); it refused to start, as designed. The launch
    scripts now refuse to run under `sudo`, and the block is opened without O_CREAT first.
  - Terminal output (the `[multi]` stop messages) was not saved; `run_g1_ctrl.sh` now copies it
    to `deploy/robots/g1/log/terminal/`.
- Caveats: the robots entered Velocity 22 s apart, and file names only give the start second,
  so lining up the two logs is approximate (the shared 1 ms end is the best common point). A
  shared clock column would make two-robot analysis exact.
- Next: payload between the robots; robot-to-robot pose for the coop NMPC (mocap or FK through
  the payload).

## 2026-12-08: v2.5, 3-finger hands (first run with them)

- Log: `velocity_2026-12-08_19-47-01.csv` (105 s, a third of it walking). Policy:
  `hands/v25_27dof`. First hardware run of v2.5. The other logs of that day are sim runs.
- Setup: the 3-finger hands mounted; the policy was trained with the dummy hands. No payload.
- Result, against the v2.4 dummy-hand runs of 2026-11-27, which use the same preset positions:

  | Preset, standing | Dummy hands, v2.4 (cm, L / R) | 3-finger hands, v2.5 (cm, L / R) |
  |---|---|---|
  | Arms down | 0.22-0.45 / 0.18-0.29 | 0.23 / 0.32 |
  | Wide-high | 0.27 / 0.51 | 0.56 / 0.80 |
  | Forward-narrow | 0.15-0.32 / 0.20-0.34 | 0.92 / 1.00 (sag 0.84 cm, 0.35 cm back) |
  | Cradle | 0.54 / 1.16 (with the 1 kg rod) | 0.84 / 0.90 (no load) |
  | Arms down, walking | 0.33 / 0.31 | 0.30 / 0.38 |

  - Arms down: unchanged, because gravity barely loads the arm joints there.
  - Arms forward: 2-5x worse. Forward-narrow shoulder pitch torque 2.9-3.4 -> 4.25 Nm;
    shoulder yaw and wrist pitch torques about double.
  - Cradle: the arm torques match the dummy-hand run with the 1 kg rod (shoulder pitch
    3.2 vs 3.2 Nm, elbow 2.6 vs 2.9 Nm). So each 3-finger hand acts like about 0.5 kg extra.
  - Orientation 1.8-3.4 deg (rod run 1.0-4.1).
  - No buzz: shake 0.02-0.05 rad/s standing, the same as the dummy hands.
  - No trips. Arms at most 0.86 of the position trip (wrist roll, shoulder roll) and 0.36 of
    the torque trip (wrist pitch); right knee 0.85.
- Caveats:
  - The comparison mixes policies (v2.4 dummy vs v2.5 3-finger). v2.5 was better than v2.4 in
    sim (0.32 vs 0.41 cm) and arms down is equal, so the loss comes from the mass, not the
    version.
  - Errors are at the model's palm site. The real 3-finger palm sits elsewhere; measure that
    frame again before grasping or the MPC.
  - Holds are short (4-9 s per preset, except arms down). No dummy-hand cradle run without load.
- Next: options to discuss: put the 3-finger hand mass into the training model and fine-tune
  v2.5 (a known, fixed mass; avoids the random hand-load training that hurt v2.6's gait), or
  an arm gravity feedforward in the deploy (no retraining, but changes the plant the policy
  was trained on).

## 2026-11-27 evening: v2.4, dummy hands + 1 kg rod

- Log: `velocity_2026-11-27_18-42-07.csv` (197 s, standing and walking). Policy:
  `hands/v24_27dof`.
- Setup: a 1 kg aluminium rod held in both hands in the 45 deg cradle preset, about 140 s.
- Result: sag 0.6-0.7 cm (sim predicted 0.7). Error L / R 0.7 / 1.2 cm and 1.9 / 2.9 deg.
  No buzz. At 130-137 s a hard push down on the rod (about 10 Nm extra shoulder torque) took
  the left ankle to 95% of its trip and the tilt to 10.7 deg; the robot recovered.
- Next: the 3-finger hands turn out to load the arms about like this rod (see 2026-12-08).

## 2026-11-27 afternoon: v2.4, dummy hands

- Logs: `velocity_2026-11-27_13-48-13.csv` (53 s, standing presets) and
  `velocity_2026-11-27_13-51-36.csv` (71 s, walking + presets). Policy: `hands/v24_27dof`.
- Result: calm. 10-25 Hz arm shake while gliding 0.25-0.53 rad/s (v2.2 on the robot: 2.1;
  sim: 0.15). One 2 s burst of 4-6 deg/step when gliding back to default, which died out.
  Settled tracking 0.1-0.8 cm and 0.5-4.5 deg.
- How the logs end, not policy faults: in the standing log a person moved the right hand on
  purpose (right wrist yaw at 0.94 of its torque trip); in the walking log the robot tripped
  on a mat while walking backward (left knee at 0.98 of its position trip).
- Next: v2.4 became the hardware baseline for the hands.

## 2026-11-26: v2.2, dummy hands

- Logs: `velocity_2026-11-26_16-29-17.csv` (55 s). Policy: `hands/v22_27dof`. The 0.3 s log
  `velocity_2026-11-26_16-28-35.csv` is probably a torque trip on the right ankle pitch
  (39 of 45 Nm, different stance); not confirmed.
- Result: calm at default for 20 s. Shakes 6-12 deg/step entering and holding "left" (arms
  wide), gliding to right, and gliding back to default. Elbows and the left shoulder carry the
  shake. Margins large (speed 29%, torque 44%, nearest position trip 12 deg away). Calm
  tracking 0.1-0.5 cm and 1-2 deg.
- Next: the shake is reproduced in sim with the robot-like stress test (hand-error jitter,
  arm stiffness). Fixed in training with stronger arm smoothness penalties (v2.3, v2.4).

## 2026-11-25: v2.1, dummy hands (first hands policy on the robot)

- Logs: `velocity_2026-11-25_16-52-17.csv`, `velocity_2026-11-25_16-52-33.csv` (short).
  Policy: `hands/v21_27dof`.
- Result: the arms buzzed at 25 Hz. Policy arm targets flipped by 10-30 deg (std) every
  step; the joints followed by 1-7 deg. No trip; stopped by hand.
- Cause: the hand-error observation is a high-gain feedback path, and v2.1 had no robustness
  to the sensing-to-action delay. Led to v2.2 (noise), v2.3 / v2.4 (arm penalties) and to the
  delay and stress tests in the sim gates.

## Earlier: locomotion-only velocity policy

- 2026-11-06, `velocity_2026-11-06_12-36-01.csv`: first run with mocap (715 s, 351 s walking).
  Forward speed about 0.65 of the command, stride 0.600 s. The right ankle pitch reached
  41.4 of 45 Nm when the stick dropped from 0.82 to 0 in 0.2 s.
- 2026-10-19, `velocity_2026-10-19_14-44-48.csv`: first free-standing walking on the robot,
  about 70 s of walking. Locomotion sim2real confirmed.
- 2026-10-16, `velocity_2026-10-16_20-02-03.csv`: shadow mode (policy runs and logs, motors
  keep the FixStand pose), zero command.
