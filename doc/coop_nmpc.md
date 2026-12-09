# Two G1s carrying a box: the advisor's cooperative NMPC

C++ version of the centralized kinematic CBF-NMPC in *G1_Cooperative_Kinematics_LaTeX.pdf*
(MATLAB: `deploy/robots/g1/nmpc/matlab/`, copied unchanged). Two G1s (v2.5 policy, unchanged)
hold a 0.5 x 0.4 x 0.1 m, 1 kg box and carry it 4 m while turning it 45 deg, past four obstacles.

Checked against MATLAB with `./g1_coop_nmpc --ideal`: same model and plant as `main_g1_coop_nmpc.m`,
same states and inputs to 5e-10 over all 300 steps, and the same failed solve at t = 16.9 s.
That check was repeated after obstacles became solver parameters (with 4 slots): still 5e-10.

## Scenarios

A scenario is a YAML file in `deploy/robots/g1/nmpc/scenarios/` (format in `advisor.yaml`):
payload waypoints (each segment = the advisor's straight-line quintic, stopping at the waypoint),
obstacles `[x, y, z, radius]`, and the run length. One solver `.so` serves all of them: the NLP
has `COOP_NOBS_SLOTS` = 6 obstacle slots, and every step the coordinator fills them with the
obstacles nearest to the formation (payload or either pelvis); unused slots are switched off.

| Scenario | What | Path, time | Sim result (v2.5, 1 kg box) |
|---|---|---|---|
| `advisor` | the note's scenario | 4 m + 45 deg, 24 s | final error 0.9-1.4 cm |
| `slalom` | poles almost on the path, alternating sides | 9 m, 66 s | 1.1 cm, peak 27 cm (ideal 24) |
| `corner` | gate, 90 deg left turn in a tight corner, second gate | 3 m + 3 m, 51 s | 1.4 cm, peak 5 cm (ideal 2) |
| `forest` | 14 pillars of different sizes, one on the path, 20 deg turn | 10 m, 72 s | 1.3 cm, peak 27 cm (ideal 23) |
| `arms` | box lifted 6 cm, lowered 5 cm, rolled +-12 deg, pitched +-10 deg, turned 25 deg, standing and walking | 4 m, 59 s | see below |
| `arms_ball` | same, but the sim grasps are ball joints (`sim_grasp: position`) | 4 m, 59 s | see below |

`arms` (2026-12-09), box tilt and height, reached vs commanded:

| | roll (cmd +-12) | pitch (cmd +-10) | lowest box (cmd 0.80 m) | palm tracking (median) |
|---|---|---|---|---|
| ideal tracking | +-9.4 | +-7.6 | 0.817 | - |
| sim, rigid grasp | +8.8 / -9.1 | +-1.9 | 0.843 | 0.5 cm, 0.6 deg |
| sim, ball grasp | +12.2 / -15.7, shaking | +8.0 / -7.6 | 0.816 | 1.5-2.0 cm, ~3 deg |

- Even with ideal tracking the NMPC reaches ~80% of the commanded tilt and lift: the hand cost
  (preferred hand pose relative to a pelvis at constant height) pulls against the payload cost.
- Rigid grasp: pitching needs both robots to rotate their palms together; the welds turn any
  disagreement into internal torque and the pitch stalls at ~2 deg (the policy sees a 2.7 cm
  palm error it cannot close). Roll, which each robot does on its own hands, works.
- Ball grasp: pitch and height match the ideal run, but the roll overshoots and shakes, and the
  palm orientation errors reach 13-18 deg: nothing holds the wrists except the policy.
  Somewhere between (a compliant grasp, e.g. a partly rotational weld) is the open question.
- Figure 7 of `plot_coop_nmpc_log.m` ("Arms") shows the palm commands vs the palm poses reached.

The new scenarios peak at ~0.25 m/s (the advisor's: 0.31 m/s). At 0.31 m/s over 9-10 m, robot B,
which walks backward, falls behind: v2.5 reaches only ~75% of a backward command, so B's
command saturates at -0.4 m/s and its arms stretch outside the workspace ellipsoid (barrier IV
down to -0.43). In the corner, B (outside the turn) walks backward and sideways at once, so the
turning leg is slower still (30 s).

New scenario:
1. Write `nmpc/scenarios/NAME.yaml`.
2. `python3 simulate/scripts/make_coop_scene.py deploy/robots/g1/nmpc/scenarios/NAME.yaml` writes
   `scene_two_g1_coop_NAME.xml` (pillars, the base safety margins on the floor, the path).
3. Check it without robots: `./g1_coop_nmpc --ideal --scenario NAME`, then plot the log.

## How it fits together

```
 g1_coop_nmpc  (coordinator, one process, 10 Hz)
   CoopNMPC class: loads g1_coop_nmpc_nlp.so (IPOPT + MA57) and g1_coop_nmpc_funcs.so
   reads:  pelvis + box poses   <- /multi_g1_sim_data_ipc_v2 ("sim mocap", written by the simulator)
   writes: per robot vx, vy, wz + palm poses -> /multi_g1_coop_nmpc_ipc
                 |                                     |
   g1_ctrl --robot a  (state CoopNMPC)        g1_ctrl --robot b  (state CoopNMPC)
   same v2.5 policy as Velocity; its velocity_commands / hand_pose_command
   observations take the coordinator's command instead of the gamepad
```

The `.so` files are built offline by `g1_coop_nmpc_formulation`, the same split as PayloadAware
(`multi_a1_payload_nmpccodegen.cpp` builds, `multi_a1_payload_nmpc.cpp` loads).

| File | What it is |
|---|---|
| `deploy/robots/g1/nmpc/include/coop_nmpc_params.hpp` | `g1_params.m`, line by line |
| `deploy/robots/g1/nmpc/formulation/g1_coop_nmpc_formulation.cpp` | `build_g1_nmpc.m`: model, constraints, costs, NLP; writes and compiles the two `.so` files |
| `deploy/robots/g1/nmpc/include/CoopNMPC.hpp`, `src/CoopNMPC.cpp` | runtime class: loads the `.so` files, warm start and fallback of `main_g1_coop_nmpc.m`, `projectToGrasp`, `reference` |
| `deploy/robots/g1/nmpc/g1_coop_nmpc.cpp` | the coordinator (`--ideal`: MATLAB replay; default: the two sim G1s; `--scenario NAME`) |
| `deploy/robots/g1/nmpc/include/CoopScenario.hpp`, `src/CoopScenario.cpp` | scenario YAML, waypoint reference, obstacle slots |
| `deploy/robots/g1/nmpc/scenarios/*.yaml` | the scenarios |
| `simulate/scripts/make_coop_scene.py` | scenario YAML -> MuJoCo scene `scene_two_g1_coop_NAME.xml` |
| `deploy/robots/g1/nmpc/matlab/compare_coop_runs.m` | one figure: ideal replay vs sim runs |
| `deploy/robots/g1/nmpc/matlab/plot_coop_nmpc_log.m` | plots a C++ log with the advisor's `plot_g1_results.m`, plus a 6th figure for the sim G1s |
| `deploy/robots/g1/include/IPC_coop_nmpc.hpp` | shared memory coordinator <-> g1_ctrl |
| `deploy/robots/g1/config/config.yaml` | new FSM state `CoopNMPC` (block `coop_nmpc`) |
| `src/assets/robots/unitree_g1/xmls/scene_two_g1_coop.xml` | template scene: robots facing each other at x = -/+0.6, box on a weld "stand", 4 palm-to-box welds (off until the grasp); the generated `scene_two_g1_coop_NAME.xml` add the scenario's obstacles (visual only) |
| `simulate/src/multi_robot_io.h`, `main_multi.cc` | ground-truth pelvis / palm / box poses to shared memory; welds the palms on request |
| `simulate/src/sim_test_input.cc`, `simulate/scripts/coop_nmpc_sim_test.sh` | scripted buttons and an unattended full run (no gamepad, no sudo) |

## Build (once)

```bash
cd deploy/robots/g1/build && cmake .. && make -j16
./g1_coop_nmpc_formulation        # writes g1_coop_nmpc_nlp.so + g1_coop_nmpc_funcs.so (~3 min, gcc -O3 on 18 MB of C)
cd ../../../../simulate/build && cmake .. && make -j16
```

Run `g1_coop_nmpc_formulation` again after changing anything in `coop_nmpc_params.hpp`
(not needed for a new scenario).

## Run with the gamepad

1. `simulate/scripts/run_two_g1_sim.sh -s src/assets/robots/unitree_g1/xmls/scene_two_g1_coop_NAME.xml`
   (NAME = advisor, slalom, corner, forest)
2. `deploy/robots/g1/scripts/run_g1_ctrl.sh a` and `... b` (two terminals)
3. `cd deploy/robots/g1/build && ./g1_coop_nmpc --scenario NAME` (third terminal; no namespace
   needed, it only uses shared memory). Same NAME as the scene: the coordinator cannot check that.
4. Gamepad (one pad drives both robots):
   - `LT + up`: FixStand. Lower the bands (key 8, three times) so the feet stand.
   - `RT + A`: Velocity. Key 9: bands off.
   - `RB + X`: **CoopNMPC**. Both robots stand; the coordinator moves the hands to the grasp poses (APPROACH).
   - `RB + A`: **start**. After 5 s of approach, once all palms are within 3 cm / 15 deg of their
     grasp points, the simulator welds the palms to the box and releases its stand. 1 s to settle,
     then the NMPC runs for the scenario's `tsim` (RUN), then both robots stand still holding the box (DONE).
   - `RB + Y`: back to Velocity. `LT + B`: Passive.
5. Plot: in MATLAB, `cd deploy/robots/g1/nmpc/matlab`, then
   `plot_coop_nmpc_log('../../log/coop_nmpc/sim_<date>.csv', 'out_dir')`.

Or everything unattended: `simulate/scripts/coop_nmpc_sim_test.sh [--scenario NAME] [--headless]`.
Plots of a run vs its ideal replay: `compare_coop_runs('ideal_NAME_<date>.csv', {'sim_NAME_<date>.csv'}, 'out.png')`.

One run per start: after DONE the box stays welded and the reference starts at the box's
initial pose, so restart the simulator (and its bridges) and `g1_coop_nmpc` for another run.

## Interface: what the NMPC sends to the policy

Section 2.1 of the note allows "the predicted relative pose at the next prediction node". Each step:
- base: `u*_0` = (vx, vy, wz) of each robot, body frame -> `velocity_commands`
- hands: the hand poses of `X*(:,1)`, relative to that node's pelvis, yaw-only frame, height above
  the floor -> `hand_pose_command` goal. The policy's own glide interpolates between steps.

The note's hand frame with `Rbar = I` is our palm frame with identity rotation: palms facing each
other, fingers forward. So no offset is needed, and `Q = Rz(pi)` makes robot B's palms face the box too.

## Safety behaviour

- **Stale command:** a command older than `cmd_timeout_s` (0.5 s), or none at all, makes the robot stand still with the hands holding (`g1_ctrl`).
- **Failed solve:** zero command, as in the MATLAB code.
- **A solve longer than 0.5 s:** the robots stand still until it ends. This happened once per run, at the tight spot (~16.9 s).
- **A robot leaves CoopNMPC** (Passive, safety trip, `RB + Y`): the coordinator stops the other robot too (DONE).
- **Hand glide limits:** 0.15 m/s and 0.5 rad/s while approaching; 0.5 m/s and 1.0 rad/s while running (the training values; Velocity uses 0.1 and 0.25).
- **Training box:** the palm goals are still clamped to the policy's training box.
- **Safety limits:** the same joint, torque and tilt limits as Velocity (YAML anchor `*g1_safety`).

## Not done yet (hardware)

- The coordinator reads poses from the simulator only. Hardware needs mocap for both pelvises and
  the box (Mocap_Est), and a real grasp instead of the welds.
- The rigid grasp is over-constrained (note, Sec. 4): in sim, each robot's palm tracking error
  (~0.5 cm, ~5 deg) becomes internal force through the box. On hardware this needs compliance.
- There is no shared e-stop yet: one robot tripping to Passive only stops the other through the
  coordinator, and that needs the coordinator to be running.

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
