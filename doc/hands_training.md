# G1 27-DoF whole-body hands policy: training notes

How the ResGAC-style end-to-end hands policies (v2.x) are trained: the curriculum,
where each setting lives, what changed in each version and why, and the tests every
new policy has to pass before it goes on the robot.

Task ids: `Unitree-G1-27Dof-HandsV21-Flat` (v2.1 to v2.5) and
`Unitree-G1-27Dof-HandsV26-Flat` (v2.6). The deploy side (observations, actions,
`deploy.yaml`) is the same for all of them.

## 1. Curriculum

Three schedules run at the same time. One iteration = 24 env steps
(`STEPS_PER_ITERATION`, must match `num_steps_per_env` in `rl_cfg.py`).

| Iteration | Stage (`hand_stages`) | Standing robots | Walking commands | Hand reward width (pos / rot) | Hand loads (v2.6) |
|---|---|---|---|---|---|
| 0 | A: stand, learn to reach | 100% | none | `pos_var` 0.02 / `rot_var` 0.2 (wide) | off |
| 1,500 | B: stand, more precise | 100% | none | 0.01 / 0.1 | off |
| 3,000 | C: start walking slowly | 30% | vx, vy ±0.3 m/s, yaw ±0.5 rad/s | 0.02 / 0.1 (walking makes it harder) | ramp starts (0%) |
| 6,000 | D: full walking | 30% | vx -0.5..0.8, vy ±0.4 m/s, yaw ±0.8 rad/s | 0.005 / 0.05 | 50% |
| 9,000 | (no change) | | | | 100%: up to 3 kg and ±10 N |
| 10,000 | E: final precision | 30% | full | 0.001 + L1 0.01 / 0.02 (~3 cm, ~8 deg) | 100% |

- **`hand_stages`**: by iteration. The latest stage whose start has passed is
  active; a new stage takes effect at the next episode resets. A smaller reward
  width means the hand reward only pays when the hand is close, which pushes for
  precision. Logged as `Curriculum/hand_stages` (0 to 4).
- **`penalty_scale`**: the style penalties (action rate, joint acceleration, body
  angular velocity, foot terms, ...) start at 10% of their weight and grow by
  performance, not iteration: up while episodes last more than 750 of 1000 steps,
  down below 150. In v2.5 it reached 100% by iteration ~550. Safety terms (joint
  limits, self-collision, falling) are never scaled. Logged as `Curriculum/penalty_scale`.
- **Hand loads (v2.6)**: by iteration, linear from 3,000 to 9,000
  (scale = (iteration - 3000) / 6000, clipped to 0..1). Not logged, because it is
  fully determined by the iteration.

Nothing depends on `max_iterations` (the learning rate schedule is `adaptive`,
KL-based), so a run can be stopped at any time and the latest checkpoint used
(saved every 100 iterations).

What to watch in tensorboard: `Curriculum/hand_stages` steps at 1.5k/3k/6k/10k;
`Curriculum/penalty_scale` should reach 1.0 early and stay there (a drop means robots
fall a lot); `Metrics/hands/error_hand_pos` and `error_hand_rot` jump at each stage
change and during the load ramp, then come down in stage E;
`Episode_Termination/fell_over` stays low.

## 2. Where each setting lives

The configs are a chain: **v2.6 → v2.1 → v2 → base**. Each function calls the
previous one and then changes a few things, so read them in that order.
All in `src/tasks/velocity/config/g1_27dof/env_cfgs.py` unless noted.

| Setting | Where |
|---|---|
| Stage list | `HAND_STAGES` (and `FULL_WALK`, `STEPS_PER_ITERATION`) near the top |
| Stage logic | `hand_training_stages` in `src/tasks/velocity/mdp/curriculums.py` |
| Penalties that are ramped | `STYLE_PENALTIES` near the top |
| Penalty ramp settings (start 0.1, 750 / 150 steps, rate) | `cfg.curriculum["penalty_scale"]` in `unitree_g1_27dof_hands_v2_flat_env_cfg` |
| Penalty ramp logic | `penalty_curriculum` in `src/tasks/velocity/mdp/curriculums.py` |
| Arm action-rate (-0.15) and arm acceleration (-2.25e-6) penalties | `action_rate_arms`, `joint_acc_arms` in `unitree_g1_27dof_hands_v2_flat_env_cfg` |
| Hand rewards, hand observations, goal library | `unitree_g1_27dof_hands_v2_flat_env_cfg` |
| Mid-width position reward, hand-error noise, walking weights 2.0 / 1.5 | `unitree_g1_27dof_hands_v21_flat_env_cfg` |
| Carry goals, walking weights 2.5 / 2.0, delay, joint friction/damping/armature, hand loads | `unitree_g1_27dof_hands_v26_flat_env_cfg` |
| Hand-load and partner-pull logic and ramp | `hand_loads` in `src/tasks/velocity/mdp/hand_loads.py` |
| Goal libraries | `scripts/build_hand_targets.py` (natural, 200k) and `scripts/build_hand_carry_targets.py` (+50k carry, palms 30-90 deg up) |
| Run name, iterations, PPO settings | `src/tasks/velocity/config/g1_27dof/rl_cfg.py` |
| Task registration | `src/tasks/velocity/config/g1_27dof/__init__.py` |

## 3. Version history

| Version | Change | Why / result |
|---|---|---|
| v2 | ResGAC-style end-to-end policy: hand pose command (18) + hand pose error (24) observations, stages A-E | 2.1 cm median at 10k; lost 15% of goals at 15k (tight kernels only) |
| v2.1 | + mid-width position reward (multi-scale) | 0.4 cm, 1.7 deg in sim. **Hardware: arms buzzed at 25 Hz** (targets flipping 20-25 deg/step) |
| v2.2 | + measurement noise on the hand error (±5 mm, ±0.03 rad) | More delay-tolerant in sim; hardware still buzzed in some poses (6-12 deg/step), about half of v2.1 |
| v2.3 | Arm action-rate -0.025 → -0.15, extra arm acceleration penalty | Calm in the robot-like stress test, but **almost stopped walking** (hand rewards ~6 vs walking 1 + 1) |
| v2.4 | Resumed v2.3 with walking weights 2.0 / 1.5 | Walking back; **calm on hardware**; carried a 1 kg rod in a 45 deg cradle pose (sag 0.6-0.7 cm) |
| v2.5 | v2.4 settings trained from scratch, 30k iterations | Better walking (back 72%, forward 0.8 m/s 93%) and position (0.32 cm); slightly worse rotation |
| v2.6 | Carry goal library, payload 0-3 kg + partner pulls ±10 N, delay 0-10 ms, joint friction/damping/armature, walking 2.5 / 2.0 | Target: palms-up carrying, robustness to loads and to the partner robot, better backward/sideways walking |

Lessons that shaped the setup:
- The hand-error observation is a high-gain feedback path: a small 25 Hz arm jitter
  becomes a large observation change, and the policy over-reacts. A deploy-side
  filter on the arm targets traded the buzz for lag; training with stronger arm
  smoothness penalties fixed it.
- Penalties only act on what happens in sim. The buzz never appears with the
  nominal sim arm, so the robot-like stress test (below) is what shows whether a
  policy is safe.
- The natural goal library samples wrist roll from only 25% of its range, so it has
  no palms-up goals; out of its goal range the policy chooses awkward arm
  configurations (right wrist roll near its limit). Hence the IK carry library.

## 4. Tests before hardware

Compare every new policy with the previous one on the same tests. All run in mjlab
(scripts currently kept outside the repo; ask before relying on them).

| Test | What | Pass |
|---|---|---|
| Walking | Fixed commands: forward 0.2 / 0.4 / 0.8 / 1.0, backward 0.4, sideways 0.4 m/s; achieved speed as % of command | No falls; at least the previous policy. Velocity-only reference: 92-100% forward, 79% back, 80% side |
| Robot-like arm stress | Hand-error jitter ×(1 + 2k) at 25 Hz with k = 0.75 / 1.0 / 1.5; arm stiffness ×2 / ×3; extra delay 10 / 15 / 20 ms; preset sequence | Arm target change ≤ ~0.5 deg/step (normal glide) for jitter ≤ 1.0 and stiffness ×3; no falls up to 15 ms. k = 0.75 reproduced the hardware buzz of v2.1 / v2.2 |
| Palm-angle sweep | 252 poses: palm angle 0-90 deg, fingers forward / 20 deg inward, 2 reaches, 3 spacings, 3 heights; glide, hold, 1 kg ramped on and off | Error < 1 cm and < 6 deg, every arm joint < 88% of range, speed < 3 rad/s, no flips, no arm contact, no fall |
| Load | Carry pose with a 1 kg load (constant force or a real rod in sim2sim), standing and walking | Sag < 1 cm, no buzz, walking speed unchanged |
| Sim2sim | The C++ deploy in MuJoCo `simulate`, presets + walking (+ the rod scene `scene_g1_27dof_rod.xml`) | Calm, tracking as in mjlab, no safety trips |

On hardware (gantry first, hand on the e-stop), check the logged arm shake in the
10-25 Hz band (`plot_deployment.py` report and the analysis scripts): v2.2 showed
2.1 rad/s while gliding, v2.4 0.25-0.53 rad/s, sim 0.15 rad/s.

Every hardware session and its results go into [hardware_log.md](hardware_log.md);
`scripts/compare_hardware_runs.py` makes its comparison tables.
