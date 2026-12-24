# Ablation results (RA-L): figures and summary tables

Copied from `deploy/robots/g1/log/coop_ablation/` (git-ignored) on 2026-12-22. Code: `deploy/robots/g1/nmpc/ablation/`,
write-up of the method behind them: `doc/ablations_ral.md`. Clips are not in git (videos/, ~0.4 GB): ask Ruturaj.

## Setup

- **Closed loop** (all figures in `closed_loop/` and `random_forest/`): MuJoCo, two G1s walking on the v2.5 RL policy, the
  lab box (1.5 kg) taped to the palms, the real coordinator with its safety monitors (grasp, command, measurement),
  simulated motion capture. NMPC at 10 Hz, IPOPT + MA57, a fixed 4 iterations per solve.
- **Ideal loop** (`ideal/`, older): the same NMPC with a perfect plant (commanded velocities happen exactly). Used for the
  first sweeps; the closed-loop results supersede it for the paper except where noted.
- Obstacles are visual only in the sim. Clearances are geometric: box (real size) and robot footprint (0.25 m circle) vs
  obstacle; `random_forest/` additionally uses the true robot and box collision meshes (MuJoCo collision detection on the
  saved states). Exception: the duck runs have a solid bar, so their contact force is physical.
- "Ours" = the deployed CBF-NMPC (byte-identical solver). Measured hand-workspace values slightly above 1 (up to ~1.2)
  for ours come from the policy's ~1 cm hand tracking error; the NMPC plans inside the workspace.

## closed_loop/ (time series, ADMM-paper style; `summary.csv` = one row per run; `per_step/` = per-step metrics)

| Figure | Study | Main result |
|---|---|---|
| `fig_cl_A_obstacles` | number of obstacle slots K (forest, 14 pillars) | solve median 52 / 62 / 64 / 68 / 69 ms for K = 0 / 2 / 6 / 10 / 14; K = 0: box 9.9 cm and a base 27.6 cm into pillars; K >= 2 safe |
| `fig_cl_B_spheres` | payload collision pieces M (slalom) | min box clearance 4.3 cm (M = 1) to 2.2 cm (M = 8), tracking RMS 16 cm (M = 1) vs 10-12 cm (M >= 2); no contact; solve time nearly unchanged. The pieces are flattened ellipsoids, not spheres (paper Type II text still says spheres) |
| `fig_cl_C_horizon` | horizon N (forest) | solve median 10 / 24 / 44 / 64 / 98 ms for N = 5 / 10 / 15 / 20 / 30 (N = 30 p95 103 ms: over the 10 Hz budget); tracking RMS 7-9 cm for all N |
| `fig_cl_D_cbf_types` | leave out one CBF type (stage9_here: post + two low bars, the 12-18 hardware scenario) | no II: box 23 cm into a bar; no V (base-obstacle): a base 33 cm into a post; no IV (workspace): hand workspace value 4.2, command monitor stops the run at 29.6 s; no VI (palm): palm turns 41 deg, command monitor holds the robots |
| `fig_cl_D_duck` | payload-obstacle CBF on / off, duck under a solid bar | ours ducks to 0.776 m, >= 7.4 cm clearance, no contact; without II the box hits the bar (up to 31 N for 20 s) |
| `fig_cl_E_delay` | command delay to each robot (advisor path; 4 runs per level) | 0 / 100 / 200 ms complete (100 ms: 3 of 4; the first run may have been disturbed by other load on the PC); 300 ms: grasp monitor stops 4 of 4 runs at 8.5-9.4 s (palms drift ~8 cm apart) |
| `fig_cl_F_baseline` | baselines (forest, slalom) | see table below |
| `fig_cl_E8_delay_eight` | command delay on the figure 8 of the mass study (`mass_eight_2kg`), 3 runs per delay, nothing else running on the PC | 0 / 100 / 200 ms: 3/3 runs complete, payload RMS 1.0 / 1.4 / 1.0 cm (run-to-run variation, no trend); 300 ms: 1/3 (two stopped by the grasp monitor at 26 and 33 s); 500 ms: 0/3 (stopped at 82-86 s, payload error up to ~20 cm before); table `delay_eight_summary.md`; logs `logs/sim_mass_eight_2kg_eight_d*_r*` |
| `fig_cl_M_mass` | box mass, unmodeled (figure 8) | 2 / 4 / 6 / 8 kg complete, payload RMS 1.0 / 1.2 / 1.5 / 1.7 cm, tape force up to 26 N at 8 kg; 10 kg: a wrist motor trips its safety limit when the box is placed -> both robots Passive |

### Baselines (`fig_cl_F_baseline`, payload RMS / distance short of the goal at the end)

| Controller | Forest (10 m) | Slalom (9 m) |
|---|---|---|
| CBF-NMPC (ours) | 7.4 cm / 1.3 cm | 12.1 cm / 1.2 cm |
| MPC (no CBFs) + one-step CBF-QP filter | 2.9 m / 1.9 m | 5.0 m / 7.6 m (deadlock at the first pole) |
| CBF-QP (high level) -> NMPC without CBFs (Kim et al. layering) | 4.0 m / 6.4 m | 4.2 m / 6.6 m |
| CBF-QP only: kinematic coordination (box P-tracking, hands rigid with the box, bases to the carry pose) + one-step CBF-QP | 38 cm / 7.2 cm | 14 cm until stopped at 22.6 s (command chatter in front of the first pole, command monitor) |

Caveats: the one-step CBF-QP uses the same discrete CBF condition as the NMPC, linearized at the nominal input (one
QP per step). In the Kim et al. layering the high-level QP became infeasible once a base was inside a pole's margin and
then returned zero velocity, which is what stalls it; a relaxed (slack) CBF-QP would be the fairer variant (not yet run).

## random_forest/ (ours vs CBF-QP only on 20 random layouts)

`layouts.png`: the 20 layouts (forest's 14 pillars, same path, goal and timing; positions random, >= 0.8 m between
pillars; not filtered by outcome). The CBFs of BOTH methods see every pillar 8 cm wider (the arms are not in the CBF
model: elbows / shoulders reached past the modelled shapes); the sim keeps the true pillars.
`results.csv`: one row per run; success = final error < 15 cm, no safety stop, the run not cut short, and no real
contact (true clearance >= 0).

| | Ours | CBF-QP only |
|---|---|---|
| Success | **13 / 20** | 3 / 20 |
| Failures | 4 wrist joint-limit trips (right wrist roll / pitch -> Passive), 3 command-monitor events (turn-rate step > 0.6 rad/s; in one of them an elbow also touched a pillar, 0.2 cm) | 15 never reach the goal (stall in front of pillars), 1 wrist trip, 1 command-monitor stop |
| Payload RMS lower than the other method | **20 / 20 layouts** | |
| RMS where both succeed (3 layouts) | 14.5 +- 2.8 cm | 115 +- 99 cm |

Our failure modes are limits outside the kinematic NMPC (joint limits, the monitor's turn-rate step); open question
whether to add a turn-rate constraint and a wrist margin to the NMPC.

Contacts in layouts 10, 12, 18 (ours) happened AFTER the wrist trip, while the robots fell (Passive; no gantry in the
sim): first contact 1.0 / 1.5 / 0.3 s after a pelvis dropped below 0.6 m; minimum true clearance before the fall
3.1 / 3.4 / 1.3 cm. In the wrist-trip layouts (10, 12, 13, 18) the palm angle relative to the pelvis was 18-27 deg in the
last 2 s before the trip, at the 25 deg palm-orientation limit (theta_max).

Logs (gzip): `random_forest/logs/` = every random-forest run (`sim_rforest_sN_{ours_i,qponly_i}_*.csv.gz`, with the
`_obstacles` and `_layout` files: obstacles = the inflated radii the CBFs used); `closed_loop/logs/` = all forest and
slalom runs (tags: ours, cbfqp = MPC + CBF-QP filter, kim = CBF-QP -> NMPC, qponly = kinematic coordination + CBF-QP,
K* / N* = obstacle-slot / horizon variants; S* are slalom payload-piece variants, nominal4 = ours on the slalom; the
first sim_forest_K2 run lost simulated mocap and stopped, the second is the valid one). Columns: see
deploy/robots/g1/nmpc/include/CoopLog.hpp (t, ok, solve_ms, iters, x0..x65, u0..u35, barriers, gres, ref0..ref17) plus
the sim extras named in each header.

## ideal/ (ideal-loop sweeps, older)

`summary.md` (all tables: obstacle slots, payload pieces, horizon, CBF types, baselines, delay), `summary_mass.md`
(MuJoCo mass study), `fig_*.png`, `results_*.csv` (one row per run).
