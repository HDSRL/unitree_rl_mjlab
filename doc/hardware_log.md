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
