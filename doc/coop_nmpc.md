# Two G1s carrying a box: the advisor's cooperative NMPC

C++ version of the centralized kinematic CBF-NMPC in *G1_Cooperative_Kinematics_LaTeX.pdf*
(MATLAB: `deploy/robots/g1/nmpc/matlab/`, copied unchanged), set up for the hardware experiment:
two G1s (v2.5 policy, unchanged) carry the lab's cardboard box taped to their rubber dummy hands.

## The setup (one pose, one box)

- **Carry pose** = the policy's `up` preset (`hands/v25_27dof/params/deploy.yaml`), the pose of the
  single-robot hardware tests: palms 0.28 m in front of the pelvis, 0.26 m apart (y +-0.13), turned
  45 deg up-and-in. The NMPC plans with it (`coop_nmpc_params.hpp`): grasp points (+-0.25, +-0.13, 0)
  on the box, pelvises 0.53 m from the box center, hand workspace +-0.15 / +-0.08 / +-0.12 m.
- **Box**: 0.59 x 0.385 x 0.165 m, 1.5 kg, resting on the four palms, its center 0.14 m above the
  palm plane (`CARRY_BOX_DZ`, measured in `calib_rest`). Its collision envelope: four flattened
  ellipsoids (0.23 m wide, 0.15 m tall, margin 5 cm): any obstacle the barriers allow stays
  >= 4.7 cm from the box.
- **Tape** (sim): one piece per hand, a soft weld stuck where the hand is at the grasp, tearing
  above 30 N for 10 ms. Untaped, the box slides off the palms within ~2 s, even standing.
- Everything else is the advisor's `g1_params.m` (horizon, weights, bounds, barriers).

The advisor's own geometry (palms on the box corners 0.40 m apart, welded box) and the check of
this C++ port against his MATLAB run (`--ideal`: same states and inputs to 5e-10 over 300 steps)
are in git up to commit b760417. So are the setups tried before the carry pose (History below).

## Scenarios

A scenario is a YAML file in `deploy/robots/g1/nmpc/scenarios/` (format in `advisor.yaml`): payload
waypoints (each segment the advisor's straight-line quintic), obstacles and the run length. One
solver `.so` serves all of them: the NLP has 6 obstacle slots, filled every step with the obstacles
nearest to the formation. Results with the walking sim robots (carry pose, 2026-12-09):

| Scenario | What | Result |
|---|---|---|
| `advisor` | the note's path: 4 m + 45 deg turn, four obstacles, 24 s | 288/288 solves, goal 1.1 cm, tape <= 14 N |
| `slalom` | 9 m around poles almost on the path, 66 s | not rerun in the carry pose |
| `corner` | gate, 90 deg left turn in a tight corner, second gate, 51 s | not rerun in the carry pose |
| `forest` | 10 m through 14 pillars, 20 deg turn, 72 s | not rerun in the carry pose |
| `arms` | box lifted, lowered, rolled +-12 deg, pitched +-10 deg, turned, 59 s | 659/659 solves, goal 0.8 cm |
| `lift` | sideways 2.4 m, the box lifted over a post between the robots | ideal run only |
| `updown` | sideways 3.2 m, over a post, then under a hanging obstacle | over +5.7 cm, under +3.9 cm |
| `drop` (test) | `advisor` without tape: the box slides off | grasp monitor stops the NMPC, robots hold |
| `tear` (test) | `advisor` with 10 N tape: tears mid-walk | grasp monitor stops the NMPC, robots hold |
| `fault` (test) | `advisor` with corrupted NMPC commands | command monitor holds or stops |
| `calib_rest` | robots standing, untaped box placed high: where it settles | box center 0.142 m above the palms |
| `mocap_fault` (test) | `advisor` with OptiTrack faults: a body lost 0.15 s, payload 0.3 m off for 0.08 s, G1_B 0.3 m off for 1 s | hold and resume; rejected, never used; stop after 0.3 s |
| `rotated` (test) | `advisor` placed at (1, 2), turned 90 deg (`sim_start`) | same as `advisor` seen from the box: final 1 cm apart |
| `zero_check` (test) | box 8 cm higher on its stand than the carry pose expects | zeroing finds 7.7 cm vertically: no start |
| `gz_*` (tests) | grasp zeroing: `_cmd` the old way (commanded palms), `_off` the box placed 2 / 1.5 / 0.5 cm, 3 deg off on the hands (`sim_box_offset`), `gz_turn_off(_cmd)` a 20 deg turn | 2026-12-11: measured grasp within 0.07 cm of the sim truth; see Safety behaviour |

Waypoints and obstacles are in the **scenario frame**: x, y and yaw relative to the box when the run
starts (x from robot A to robot B), heights above the floor. The coordinator places the scenario
at the measured box when RUN starts, so on hardware the formation can start anywhere in the room.

New scenario: write `NAME.yaml`, then `python3 simulate/scripts/make_coop_scene.py
deploy/robots/g1/nmpc/scenarios/NAME.yaml` (writes `scene_two_g1_coop_NAME.xml`), and check it
without robots: `./g1_coop_nmpc --ideal --scenario NAME`.

## How it fits together

```
 OptiTrack -> multi_mocap_bridge (hardware)  |  sim_mocap (sim)  -> UDP 127.0.0.1:15000, 120 Hz
                                                                     G1_A torso, G1_B torso, Payload
 g1_coop_nmpc  (coordinator, one process, 10 Hz)
   CoopNMPC class: loads g1_coop_nmpc_nlp.so (IPOPT + MA57) and g1_coop_nmpc_funcs.so
   reads:  torso + payload poses <- UDP (MocapReceiver, config/mocap.yaml)
           palms and torso-in-pelvis (forward kinematics) <- each g1_ctrl's status
   pelvis = mocap torso * (FK torso in pelvis)^-1; palms = FK placed with that pelvis
   writes: per robot vx, vy, wz + palm poses -> /multi_g1_coop_nmpc_ipc
                 |                                     |
   g1_ctrl --robot a  (state CoopNMPC)        g1_ctrl --robot b  (state CoopNMPC)
   same v2.5 policy as Velocity; its velocity_commands / hand_pose_command
   observations take the coordinator's command instead of the gamepad
```

The `.so` files are built offline by `g1_coop_nmpc_formulation`, the same split as PayloadAware.

| File | What it is |
|---|---|
| `deploy/robots/g1/nmpc/include/coop_nmpc_params.hpp` | `g1_params.m`, with the carry pose and the lab's box |
| `deploy/robots/g1/nmpc/formulation/g1_coop_nmpc_formulation.cpp` | `build_g1_nmpc.m`: model, constraints, costs, NLP; writes and compiles the two `.so` files |
| `deploy/robots/g1/nmpc/include/CoopNMPC.hpp`, `src/CoopNMPC.cpp` | runtime class: loads the `.so` files, warm start, `projectToGrasp` |
| `deploy/robots/g1/nmpc/g1_coop_nmpc.cpp` | the coordinator: stages, measurement, safety layers, logging (`--ideal`: no robots) |
| `deploy/robots/g1/nmpc/include/CoopScenario.hpp`, `src/CoopScenario.cpp` | scenario YAML, waypoint reference, obstacle slots |
| `deploy/robots/g1/nmpc/scenarios/*.yaml` | the scenarios |
| `simulate/scripts/make_coop_scene.py` | scenario YAML -> MuJoCo scene `scene_two_g1_coop_NAME.xml` |
| `deploy/robots/g1/nmpc/matlab/plot_coop_nmpc_log.m`, `compare_coop_runs.m` | plots of a C++ log |
| `deploy/robots/g1/include/IPC_coop_nmpc.hpp` | shared memory coordinator <-> g1_ctrl (v2: status carries the palms) |
| `deploy/robots/g1/config/config.yaml` | FSM state `CoopNMPC` (block `coop_nmpc`) |
| `src/assets/robots/unitree_g1/xmls/scene_two_g1_coop.xml` | template scene (the generated scenes set the robots, the box, the tape and the obstacles) |
| `simulate/src/multi_robot_io.h`, `main_multi.cc` | ground-truth poses to shared memory; releases the box's stand, sticks and tears the tape |
| `simulate/src/sim_test_input.cc`, `simulate/scripts/coop_nmpc_sim_test.sh` | scripted buttons and an unattended full run (no gamepad, no sudo) |

## Build (once)

```bash
cd deploy/robots/g1/build && cmake .. && make -j16
./g1_coop_nmpc_formulation        # writes g1_coop_nmpc_nlp.so + g1_coop_nmpc_funcs.so (~4 min)
cd ../../../../simulate/build && cmake .. && make -j16
```

Run `g1_coop_nmpc_formulation` again after changing `coop_nmpc_params.hpp` (not for a new
scenario). The coordinator and both `g1_ctrl` must come from the same build (IPC version).

## Run

Scripts, one per purpose (no options to remember):

| Script | What |
|---|---|
| `simulate/scripts/coop_sim.sh SCENARIO` | simulation, one full run on the screen (everything starts and stops by itself) |
| `simulate/scripts/coop_sim_shadow.sh SCENARIO` | simulation, shadow: the robots only hold once the box is on; reports the first command |
| `simulate/scripts/coop_sim_real_mocap_shadow.sh SCENARIO` | rehearsal: sim robots, the REAL OptiTrack (calibrated offsets), shadow; needs the bridge, or a recorded session replayed with `deploy/robots/g1/scripts/coop_mocap_replay.py LOG [HH:MM:SS]` |
| `deploy/robots/g1/scripts/coop_hw_mocap_bridge.sh` | hardware: the OptiTrack bridge (`Mocap_Est/`, this repo) to the coordinator |
| `deploy/robots/g1/scripts/coop_hw_mocap_check.sh` | hardware, no robot: what the coordinator would measure from OptiTrack (calibration) |
| `deploy/robots/g1/scripts/coop_hw_shadow.sh SCENARIO` | hardware, shadow: real robots and OptiTrack, the robots only hold |
| `deploy/robots/g1/scripts/coop_hw_run.sh SCENARIO` | hardware, real run (asks for the safety checklist first) |

The simulator scripts also start `sim_mocap`, the simulator as OptiTrack: the coordinator measures
exactly as on hardware. (`coop_nmpc_sim_test.sh` underneath: `--headless`, and coordinator options
after `--`, e.g. measurement noise `-- --noise-palm 0.5 --noise-palm-bias 1`.)

Shadow: everything runs and is logged, but from RUN on both robots only hold (no walking, hands at
the zeroed grasp). It reports how far the first command's palm targets are from the held palms
("ok", or "LARGE: check frames and mocap offsets"): the frame and calibration check before
anything moves.

### Hardware

One PC; the two-robot network setup of the shared-stop test (doc/hardware_log.md, 2026-12-09).
The coordinator and the mocap bridge run in the NORMAL namespace (plain terminals).
```bash
sudo deploy/robots/g1/scripts/two_g1_hw_netns.sh up <adapter_a> <adapter_b>   # one namespace per robot
deploy/robots/g1/scripts/run_g1_ctrl.sh a eth_g1a                              # terminal 2
deploy/robots/g1/scripts/run_g1_ctrl.sh b eth_g1b                              # terminal 3
deploy/robots/g1/scripts/coop_hw_mocap_bridge.sh                              # terminal 4
deploy/robots/g1/scripts/coop_hw_shadow.sh stage2_hold                         # terminal 5
```
Remote sequence (the same in sim: the sim scripts press it):

| Step | Buttons (each robot) | What happens |
|---|---|---|
| 1 | L2 + up, then R2 + A | FixStand, then Velocity |
| 2 | d-pad up | carry pose (the policy's up preset), no NMPC |
| 3 | - | strap the box on (sim: it waits on its stand above the palms) |
| 4 | RB + X | CoopNMPC: the hands stay where they are |
| 5 | RB + A (one remote) | start: zeroing 1 s (sim: stand released, tape stuck), then the NMPC |
| end | RB + Y, then Y | back to Velocity (hands stay); unstrap; Y: default hands |
| stop | L2 + B (either remote) | both robots Passive |

Switching directly between Velocity and CoopNMPC keeps the hand targets (g1_ctrl carries them over),
so a strapped box is never pulled; coming from FixStand the hands start at the default pose.

### Calibration (config/mocap.yaml)

Current method (2026-12-11): `deploy/robots/g1/scripts/coop_hw_calibrate.py`, from loose markers on
the floor, no box on the hands, no assumed grasp, nothing typed in.
- Motive: rigid bodies `G1_A`, `G1_B` (torso markers; G1_A on robot a), `Payload` (box markers, a
  center marker among them); Data Streaming pane: "Unlabeled Markers" and "Asset Markers" on (the
  script reads Motive's NatNet stream; its rigid-body poses equal the VRPN bridge's: 0.05 mm, 0.02 deg).
- Robot: standing still in Velocity (sticks at zero, g1_ctrl logging), 4 floor markers touching the
  middle of the toe and heel edges of both feet. Each foot separately: heading and position from its
  2 markers, tilt from the pelvis IMU, leg FK -> torso_link; the feet must agree (2 cm / 2 deg).
- Box: lying flat, 4 floor markers at its bottom corners (heading), center from its center marker,
  height = floor + half the box. Its "A" end (robot A's) is chosen from the Payload rigid body's frame
  and printed: label the box ends and always put A toward robot A (turned 180 deg, the zeroing refuses).
- Run `coop_hw_calibrate.py` (records 20 s, calibrates whatever it finds) or
  `coop_hw_calibrate.py NATNET_CSV` (again from a recording). It never edits config/mocap.yaml: it
  prints the lines that passed every check and saves all checks in
  `deploy/robots/g1/calibration/mocap_<date>/calib_<time>.yaml`. Marker offsets (center 13 mm out
  from the edge, 20 mm up), search radii, recording length: `calibration/floor_markers.yaml`.
- 2026-12-11 results, data and accuracy: `deploy/robots/g1/calibration/mocap_2026-12-11/`
  (README). Recalibrate after moving markers or editing a rigid body in Motive.
- `deploy/robots/g1/scripts/coop_hw_live_view.py`: live top view of each robot's base (pelvis) and
  torso and the payload frame, as the coordinator computes them (waist taken as 0); listens to
  NatNet, so it runs alongside the bridge and the coordinator.

Older methods (kept for reference):
- Box on the palms: Motive: Z up, VRPN at 120 Hz, rigid bodies `G1_A`, `G1_B`,
  `Payload` (pivot at the center of the top face). The rigid bodies may be
  oriented any way: the calibration finds each one's offset.
- Record a still window: both robots standing in Velocity, d-pad up (carry pose), box on the
  palms, nobody touching, ~20 s or more, while `deploy/robots/g1/scripts/coop_hw_mocap_record.py`
  records the stream (to `deploy/robots/g1/log/mocap/mocap_<date>.csv`; `g1_ctrl` logs the joint
  angles in Velocity). `coop_hw_mocap_quality.py MOCAP_CSV [START END]` reports the stream quality
  (poses/s, dropouts, rejected jumps, noise, payload vs torsos).
- `deploy/robots/g1/scripts/coop_hw_mocap_calibrate.py MOCAP_CSV LOG_A LOG_B START END` (window on
  the PC clock, HH:MM:SS) prints `torso_offset_a`, `torso_offset_b`, `payload_offset` for
  `config/mocap.yaml`. It fits each torso's yaw and position so that its palms (forward kinematics,
  torso tilt from the IMU) land on the box's grasp points, and checks the pelvis height from mocap
  against the feet on the floor (independent of the fit).
- 2026-12-10: palms within 0.7 / 0.3 cm, pelvis height within +0.8 / +0.2 cm. Data, the exact
  commands and a tape-check table: `deploy/robots/g1/calibration/mocap_2026-12-10/`. Keep a folder
  like it for every calibration. Recalibrate after moving markers or editing a rigid body. Then `--hardware --shadow` must zero the grasp under ~2 cm
  and report the first command "ok".

Box-free calibration (no grasp assumption; preferred), with the recorder running:
- Each robot, in Velocity, without the box: stand still ~5 s, walk straight forward ~2 m and back
  (left stick only), turn in place a full turn each way (right stick only).
  `coop_hw_mocap_calibrate_robots.py MOCAP_CSV LOG_A LOG_B [START END]` gives `torso_offset_a/b`:
  yaw from the forward walk, height and tilt from the legs and the IMU standing, horizontal
  position from the turns. In sim (known answer): yaw within 0.5 deg, tilt 0.1 deg, height 1 mm;
  the horizontal position only within ~2 cm (the robot does not turn about a fixed point: each
  turn's center is ~10 cm off, opposite turns roughly cancel). For a better horizontal position:
  two temporary markers on the hip pitch motor caps (the pelvis center between them).
- The box alone, lying flat, long side along a tape line from robot A's end to robot B's end:
  `coop_hw_mocap_calibrate_payload.py MOCAP_CSV START END [LINE_YAW_DEG]` gives `payload_offset`.
- Where the hands hold the box is then measured at every run by the zeroing; with this
  calibration a large zeroing (> 2 cm) means a real placement or calibration problem.

### Stages (slow, simple, safe)

Robots in gantries, one operator per remote on L2 + B. Shadow first for every new setup.

| Stage | Scenario | Sim (walking robots, 2026-12-10) |
|---|---|---|
| 1. shadow | any, `coop_hw_shadow.sh` | first command 0.9 cm / 0.4 deg ok |
| 2. hold | `stage2_hold`: NMPC live, reference still, 30 s | box stays (0.6 cm), arm shake 0.003 rad/s, tape 10 N |
| 3. lift | `stage3_lift`: standing, box up 3 cm and down, twice | 0.3 cm at the end, tape 9 N |
| 4. walk | `stage4_walk`: 1 m straight in 20 s | goal 1.0 cm, arm shake 0.021, tape 10 N |
| 5. advisor slow | `stage5_advisor_slow`: the advisor's path at half speed, virtual obstacles | goal 1.4 cm, arm shake 0.031, tape 12.5 N |

Then real foam obstacles (`lift`, `updown`). After each stage: hardware log entry, compared with the
sim run of the same scenario.

## Interface: what the NMPC sends to the policy

Each step (Sec. 2.1 of the note, "the predicted relative pose at the next prediction node"):
- base: `u*_0` = (vx, vy, wz) of each robot, body frame -> `velocity_commands`
- hands: the hand poses of `X*(:,1)`, turned up-and-in by the carry tilt, relative to that node's
  pelvis, yaw-only frame, height above the floor -> `hand_pose_command` goal.
The palms measured for the NMPC come from each robot's forward kinematics (joint angles + IMU, the
policy's own `hand_pose_error` frame), placed in the world with the pelvis pose: the exact inverse
of the command conversion.

## Safety behaviour

**Before every hardware session, and after any change to the coordinator, g1_ctrl's CoopNMPC state or
the hand handling:** `simulate/scripts/coop_safety_tests.sh` (7 sim runs, ~10 min, viewer on; one case:
`coop_safety_tests.sh NAME`). Cases: start refused (shadow and normal), shadow run then RB + Y with the
box on, run then RB + Y, coordinator killed mid-run, one robot leaving mid-run, mocap faults. Each must
show no safety stop, no Passive, no invalid command, valid hand rotations, no hand-target jumps, hands
held where CoopNMPC started (`simulate/scripts/coop_safety_check.py` reads what the robots received).
Command checks (2026-12-11, after a refused start in shadow sent an all-zero hand rotation and snapped
a wrist at 18 rad/s on hardware): the coordinator never sends a command with a non-finite number, a
hand position beyond 1 m or a non-unit quaternion (it stops instead), and g1_ctrl ignores such a command
(stands still, hands hold). After a "hands kept" switch g1_ctrl ignores the hand buttons until they are
released (RB + Y contains Y = hands to default).

Soft faults, decided by the coordinator: both robots **hold** (no walking, hands at the last good
command); a short glitch resumes, a lasting one stops for good (DONE).
- **Mocap monitor** (`config/mocap.yaml`, `safety`): per body, a pose is new only when the bridge's
  seq changed (the bridge re-sends the last packet when a body is lost); lost after 50 ms without a
  new pose; a pose farther than the body can have moved (3 cm / 5 deg + 1 m/s / 120 deg/s times the
  gap, capped at 0.1 s) is rejected, so a body is never re-placed where it cannot have walked.
  Every cycle all three bodies fresh and plausible (heights, tilt < 30 deg, robots 0.75-1.6 m
  apart), else hold; 3 cycles (0.3 s): stop. The start waits for a good measurement (`mocap_fault`).
- **Grasp zeroing** (`grasp_zero: fk`, default since 2026-12-11): while the box settles (sim) or after
  taping (hardware), averaged over 1 s: where each palm really is on the box (forward kinematics of the
  actual joints, placed on the mocap base, in the mocap payload frame) and the policy's tracking error
  (FK palm - commanded palm). The NMPC then holds the box at the measured grasp (the hands start on it;
  its model carries the lever arm p_h - p_o, so the solver needs no regeneration), and every hand
  command takes the tracking error off: the first command equals the one already sent. No start if a
  palm is > 8 cm (3 cm vertically) or 20 deg from its nominal grasp: only gross mistakes (box not on
  the hands, wrong calibration, box turned 180 deg; `zero_check`). Sim, 2026-12-11 (`stage*`, `gz_*`):
  measured grasp within 0.07 cm of the truth; at the start the bases move < 1.3 cm and the hand
  commands < 0.4 cm (old zeroing: 4-8 cm and 3-5 cm), tape peaks 1 N in hold and lift (old 7-9 N);
  tracking as before or better. `grasp_zero: command` is the old way (commanded palms vs nominal,
  offset added to the palm targets, start limit 5 cm).
- **Grasp monitor**: the measured palms vs where the rigid grasp puts them for the measured box
  (needs mocap on the box). Over 5 cm / 20 deg: hold; 2 cycles in a row: stop. Catches a box
  sliding off or a tape tear (`drop`, `tear`).
- **Command monitor**: an NMPC command is sent only if it is finite, the walking command is inside
  the NMPC bounds and jumps <= 0.5 m/s / 0.6 rad/s per step, and each palm target jumps <= 8 cm /
  15 deg, stays in the workspace box and within 35 deg of the carry orientation. A failed solve
  counts as a bad command. 3 in a row: stop (`fault`).
- **Stale command**: older than `cmd_timeout_s` (0.5 s): the robot stands still (`g1_ctrl`).

Hard faults, decided by `g1_ctrl`: joint, torque or tilt limit, lost robot state, `L2 + B`,
Ctrl+C: that robot goes Passive (damping) and the **shared stop** sends the other robot to Passive
too (decided 2026-12-09: the box couples them, so one falling would trip the other anyway). Needs a
gantry for each robot.

## Not done yet (hardware)

- Calibrated 2026-12-11 (above); robot A's heading is the least certain part (+-3 deg): confirm it
  (straight walk, or redo with the script) before walking. Then `--hardware --shadow` must report "ok".
- The forward-kinematics palm height assumes a flat floor and the lower foot on it: check it on
  hardware against mocap hand markers (without the box).
- `run_hand_speed` (config.yaml) is still the training value 0.5 m/s; 0.15 suggested (hardware
  config: needs a decision).

# History: setups tried before the carry pose (removed 2026-12-09; code in git up to b760417)

## Resting box (no grasp), 2026-12-09: not stable yet

The real G1s have rubber dummy hands (no fingers to close), so the box must rest on the palms.
Scenario `advisor_rest` (`sim_grasp: rest`, `palm_tilt_deg: 45`): rubber hands collide
(generated `scene_g1_27dof_handcontact.xml`), box 0.56 x 0.50 x 0.10 m, 1 kg, friction 0.6, no
welds. The coordinator turns the palms 45 deg up-and-in, slides them in 4 cm under the box,
lifts to contact, releases the stand, and stops both robots if the box falls. For a resting box
the payload pose is fitted to the four palms (not taken from the box): following the box made the
hands chase it down when it slid.

Result: the box falls after 2-6 s of walking. Contact forces flicker 0-13 N per hand and friction
is saturated: the box hops and walks off. Causes found:
- The two robots' palms move 1-2 cm relative to each other while walking (rigid-fit residual
  mean 10 mm, 95% 21 mm), out of phase, so a box spanning both robots rocks on its 4 supports.
  (Welded, the box itself held the palms together: 0.1 mm.)
- (Corrected below: the arm shake measured in this run, 0.09 rad/s, was caused by the hopping box.
  In a clean walk the sim arms shake LESS than the hardware.)
- One robot with a rod across its own two palms (`scene_g1_27dof_rod.xml`, hardware 11-27) is
  stable: those two palms move together.
Shake tests (palms moved like the walking robots'): a box as wide as the hand spacing slides
sideways and drops between one robot's hands within ~2 s; wider boxes last longer (0.50 m: 20 s).

## One palm under, one on the side (`advisor_sidepalm`, `hold_sidepalm`), 2026-12-09: fails in ~3 s

Rubber dummy hands, no fixtures: each robot presses its left palm on a long side face (diagonal
corners) and holds its right palm up (70 deg; 90 drove the right wrist roll past its limit) under
the box. Grasp layout `side_palm` (own solver: `./g1_coop_nmpc_formulation side_palm`), box
0.58 x 0.31 x 0.10 m, 1 kg, friction 0.8. The box is held at the start (4-9 N per palm), then:
- Only two palms are under the box (diagonal), so it needs the side palms' squeeze to stay level.
  The policy tracks positions, not forces: side palms aimed 1.5 cm into the face lose contact
  (palm errors ~1 cm); aimed 3 cm in, the policy pushes harder while blocked, side force climbs
  3 -> 15 N in 2 s, the box pops out, both right elbows hit their safety limit. Same standing still.
- The diagonal squeezes also twist the box (couple ~ squeeze x 0.34 m).
- Payload estimate (`payload_estimate`): `palms` drifts (nothing anchors it to the box, the side
  palms slid off the faces), `box` makes the hands chase the box's tilt, `hybrid` (x, y, yaw from
  the box; height, roll, pitch from the palms) is the best of the three.
Conclusion: without fingers or fixtures, holding needs either a statically stable support (three
or more palms under the box) with steadier palms, or force-aware hands (a policy that holds a
contact force: the grasp compliance the advisor's note asks for on hardware).

## Tray (`hold_tray`, `advisor_tray`), 2026-12-09: holds standing, not yet walking

All four palms under the box, turned 70 deg up-and-in, the box resting on them (four supports,
nothing squeezes). The palms stay at the advisor's grasp points (0.85 m); the box rests on top,
its center 0.102 m above them (`sim_box dz`), so the advisor's solver is used unchanged. (Palms at
0.75 m under a box centered at 0.85 drove the right elbow past its limit during the approach.)
Box 0.58 x 0.50 x 0.10 m, 1 kg, friction 0.8; payload estimate `hybrid`, no squeeze.
- Standing (`hold_tray`, 25 s): all palms in contact 98-100%, tilt <= 0.4 deg, slip <= 3 mm.
- Walking (`advisor_tray`): carried 0.6 m / 7.8 s, then palm contact dropped to 61-78% (the box
  hops on the jolting palms), it slid 9.6 cm and tilted 20 deg; robot B's left elbow hit its
  safety limit following it, robot A then tripped on ankle torque.
The open question is the palms' motion while walking.

## Arm calibration, 2026-12-09: the sim is calmer than the hardware

Arm joint velocity RMS in 10-25 Hz (mean over the 14 arm joints), walking segments only:
| | walking | standing |
|---|---|---|
| hardware 11-27 (v2.4, rod in the cradle, 0.20 m/s) | 0.050 | 0.030 |
| hardware 12-08 (v2.5, 3-finger hands, 0.27 m/s) | 0.065 | 0.037 |
| sim, v2.5, cradle preset, no box, 0.25 m/s (side by side) | 0.023 | 0.035 |
So in a clean walk the sim arms shake about half as much as the real ones (part of the hardware
number may be encoder velocity noise). The sim does not exaggerate the palm motion; the tray
failure happened with calmer-than-real arms. Giving the sim arms their real motor inertia
(g1_27dof_constants.py: 0.0036 / 0.0043 instead of the generic 0.01) made both wrist-roll joints
unstable at once (19 rad/s, safety trip): the simulator applies the motor PD explicitly every 2 ms
and needs the extra armature. A faithful sim of the arms would need implicit PD (MuJoCo position
actuators with the training kp/kd) in unitree_mujoco_multi.

## Taped box (`advisor_tape`, `slalom_tape`), 2026-12-09: works

The box rests in the 45 deg rubber-hand cradle (palms carry the weight) and one piece of "tape" per
hand stops it lifting off or sliding: a soft weld (solref 0.05 s) stuck where the hand is at the
grasp, that tears above 30 N for 10 ms (`sim_tape`), so it doubles as a fuse. Box 0.56 x 0.40 x
0.10 m, 1 kg, friction 0.8; payload estimate `box`; the advisor's solver.
| | advisor_tape (4 m, 30 s) | slalom_tape (9 m, 74 s) |
|---|---|---|
| final payload error | 1.4 cm | 1.4 cm |
| tape force, mean / peak per hand | 3.5-5 / 8.8-12 N | 3.4-5.1 / 11-13 N |
| palms in contact | 92-100% | 95-99% |
| box tilt / slip on the hands | 2.2 deg / 2 mm | 2.0 deg / 2 mm |
| solves, safety trips | 285/285, none | 713/713, none |
In the tight obstacle pass (16-18 s) the palms briefly lose contact; the tape carries the box
there. So tape or Velcro that holds ~15 N per hand is enough in sim; one rated ~30 N gives margin
and still tears if a robot falls. Figures: log/coop_nmpc/plots_advisor_tape, plots_slalom_tape
(figure 8 "contact": palm and tape forces).
