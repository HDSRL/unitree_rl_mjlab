# RA-L ablations of the cooperative CBF-NMPC: what was run and what it shows

Run 2026-12-20 in the worktree `unitree_rl_mjlab_ablations` (branch `ablations_ral`, nothing committed).
Full tables: `deploy/robots/g1/log/coop_ablation/summary.md` (A-F) and `summary_mass.md` (mass).
Figures: `deploy/robots/g1/log/coop_ablation/fig_*.png`. Raw rows: `results_<study>.csv`, one per-step log per run.

## How the tests were done (read this first)

**Ablations A-F: the `--ideal` loop.** The NMPC runs exactly as deployed (same solver, MA57, 4 IPOPT
iterations, 10 Hz), but the "robots" are perfect: whatever base and hand velocities the NMPC commands
happen exactly. No MuJoCo, no policy. This isolates the *controller*: if something goes wrong here, it is
the NMPC's fault, not the walking policy's. The price: effects that come from the robots lagging
(the real problem on hardware) do not show up here.

- Every variant is a separate solver `.so`, built by `g1_coop_nmpc_formulation` with options. Without options
  it writes C code **byte-identical** to the deployed solver (checked with `cmp`), so "our method" in every
  table is exactly what ran on the robots.
- Timing: one process at a time, pinned to one CPU core, single-threaded BLAS, nothing else running.
- Safety is measured from the **real geometry**, not from the barrier functions: the real box (0.59 x 0.385 x
  0.165 m), the palm (5 cm sphere), the robot footprint (25 cm circle), against **all** obstacles of the
  scenario (not only the 6 the solver sees). Negative clearance = contact. `ws_max` > 1 = a hand outside its
  workspace ellipsoid.

**Mass ablation: closed loop in MuJoCo** (`coop_sim.sh`): two G1s walking on the v2.5 policy, taped box,
sim mocap, the real coordinator with all its safety monitors. Only the box mass changes; the NMPC never knows it.

Scenarios used: `advisor` (4 m, 45 deg turn, 4 obstacles), `forest` (10 m, 14 pillars), `slalom` (9 m),
`corner`, `stage9_here` (3 obstacles incl. 2 bars, the 12-18 hardware run), `stage6_over_back` (lift over
posts), `stage7_duck` (duck under a bar), `stage10_eight` (the 12-19 hardware figure 8).

---

## A. Number of obstacles (obstacle CBFs) vs solve time  (`fig_A_obstacles.png`)

**Question.** Each obstacle slot adds 10 barrier rows per horizon node (4 payload pieces + 4 hands + 2
bases). How does the solve time grow, and what happens without them?

**Result** (forest, 14 obstacles; advisor is the same within ~1 ms):

| slots K | barriers/node | median ms | p95 ms | contact? |
|---|---|---|---|---|
| 0 | 9 | 48 | 51 | yes: box 9 cm into a pillar, a base 24 cm |
| 2 | 29 | 59 | 63 | no |
| 6 (deployed) | 69 | 61 | 67 | no |
| 14 | 149 | 66 | 85 | no |

Converged solves (IPOPT to 1e-6) have almost the same median (48 -> 68 ms) but much longer tails
(p95 50 -> 167 ms, max 281 ms): that is why the deployed solver uses a fixed 4 iterations.

**What it means.** The first obstacle slot costs ~10 ms (48 -> 58 ms); each further slot only ~0.6 ms
(58 -> 66 ms from 1 to 14 slots, 19 -> 149 barriers per node). Everything stays inside the 100 ms budget. Without obstacle CBFs, the box and
the bases hit obstacles. With slots, these scenarios were already safe at K = 1-2 because the slots always
hold the nearest obstacles; the K = 6 default is margin for denser scenes.

**For the paper:** "Solve time grows approximately linearly with the number of obstacle constraints,
from 48 ms without obstacle CBFs to 58 ms with one obstacle and 66 ms with 14 (149 barrier constraints per node), all within
the 100 ms sampling time."

![A: solve time vs obstacle slots](../deploy/robots/g1/log/coop_ablation/fig_A_obstacles.png)

## B. Number of payload collision pieces (`fig_B_spheres.png`)

**Question.** The box is covered by M flattened ellipsoids. Fewer pieces = fewer constraints but each piece
must be bigger to cover the box, so the controller stays farther from obstacles than needed.

I built grids of 1, 2, 4, 6, 8 and 12 pieces, each piece the smallest flattened ellipsoid that covers its
cell of the box (rule in the formulation's `--spheres` option), plus the deployed 4.

| pieces M | advisor: min box clearance | advisor: tracking RMS | slalom: tracking RMS | median ms |
|---|---|---|---|---|
| 1 | 7.6 cm | 5.2 cm | 8.0 cm | 59 |
| 2 | 6.3 cm | 3.7 cm | 6.0 cm | 62 |
| 4 (deployed) | 6.3 cm | 4.1 cm | 6.8 cm | 61 |
| 8 | 5.3 cm | 3.4 cm | 5.6 cm | 65 |
| 12 | 5.1 cm | 3.5 cm | 5.7 cm | 63 |

**What it means.** No piece count caused a contact. More pieces = a tighter envelope: the box passes 2.5 cm
closer to obstacles and tracks the reference 1.5-2.5 cm better, at a few ms. The gain flattens after
6-8 pieces. **M = 4 is a reasonable middle**, and the solve time barely depends on M (the pieces only add
barrier rows; the expensive part is the factorization of the dynamics).

![B: payload pieces](../deploy/robots/g1/log/coop_ablation/fig_B_spheres.png)

## C. Prediction horizon N (`fig_C_horizon.png`)

**Question.** Justify N = 20 (2 s).

**Result.** Solve time is almost exactly linear in N: 9 / 24 / 42 / 61 / 96 / 135 ms for N = 5 / 10 / 15 /
20 / 30 / 40. **N = 30 already uses the whole 100 ms** (p95 100-160 ms).

Surprise: **tracking does not depend on N** in the ideal loop (every scenario within 3 mm across N = 5..40).
What does depend on N is **constraint satisfaction** with the fixed 4 iterations. On `stage9_here` (3 close
obstacles), steps with a hand outside its workspace: 347 (N=5), 66 (N=10), 47 (N=15), 35 (N=20), 2 (N=30).

**What it means / honest wording.** N = 20 is the longest horizon that fits the 10 Hz budget with margin,
and longer horizons keep the coupled constraints satisfied better in tight scenes. Do NOT claim that a
longer horizon improves tracking: with perfect robots it does not. (It may on hardware, where the robots lag,
but that is untested: it would need closed-loop MuJoCo runs with N = 10 / 20.)

![C: horizon](../deploy/robots/g1/log/coop_ablation/fig_C_horizon.png)

## D. Leave out one CBF type

Results in `summary.md`, section D. In short (contact = real geometry):

| removed | what happens |
|---|---|
| II payload-obstacle | **box hits obstacles**: forest -6.8 cm, slalom -8.6 cm, stage9 -16.4 cm (244 steps), duck -2.1 cm (203 steps: the box goes straight through the bar) |
| IV hand workspace | **hands leave the arm workspace**: e'Pe up to 5.7-13.5 (58 on stage9); the base and arms disagree about who moves |
| Vo base-obstacle | **robots walk into obstacles**: bases 2 to 33 cm inside an obstacle (13-606 steps) |
| VI palm orientation | palm turns 37 deg on stage9 (limit 25; the hardware command monitor stops at 35) |
| I hand-torso, III hand-obstacle, Vb base-base | **no effect in any scenario** |
| all | everything collides |

**Why I, III, Vb do nothing here:** with the rigid grasp the two robots are always ~1.06 m apart (Vb never
gets close), the hand workspace (IV) keeps the hands away from the torso (I), and the box envelope (II)
reaches obstacles before the hands do (III). They are redundant **in the carry pose**, not useless in general
(a different grasp or a pose with the hands near the body would need them). Say this honestly; a reviewer
will ask.

## F. Baselines: CBFs over the horizon vs a zero-horizon CBF-QP (summary.md, section F)

Four controllers on the same 8 scenarios:

1. **ours**: CBFs at all 20 horizon steps.
2. **CBF on the first step only**: the same NMPC, barriers only at step 1.
3. **MPC + CBF-QP** (the layered structure of J. Kim et al., your ADMM paper's baseline): the NMPC *without any
   barrier* plans, and its first input goes through a one-step CBF-QP safety filter with all barrier types
   (linearized at the nominal input, qpOASES, 0.15 ms).
4. **MPC + exact one-step filter**: the same filter re-linearized up to 5 times (an SQP), so the one-step CBF
   condition of the nonlinear model holds. I added this because the plain QP's linearization is poor for
   large corrections: its true one-step violation reached 0.3-0.7 (see below). A reviewer could call
   the plain QP a weak baseline; the exact filter answers that.

Payload tracking RMS [m] (no controller hit an obstacle in any scenario):

| scenario | ours | CBF first step | MPC + CBF-QP | MPC + exact filter |
|---|---|---|---|---|
| advisor | 0.041 | 0.049 | 0.205 | 0.205 |
| forest | 0.033 | 0.039 | **1.994** | 0.568 |
| slalom | 0.068 | 0.077 | 0.918 | 0.570 |
| stage9_here | 0.179 | 0.189 | 0.851 | 0.785 |
| stage6_over_back | 0.071 | 0.072 | 0.328 | 0.079 |
| stage7_duck | 0.084 | 0.084 | 0.096 | 0.092 |

Hand-workspace violations (steps outside), stage9 / slalom / forest: ours 35 / 0 / 0, first-step 429 / 17 / 0,
CBF-QP 792 / 333 / 334, exact filter 653 / 182 / 82.

**What it means.**
- The layered baseline stays collision-free, but it **tracks 5-60x worse in cluttered scenes** and breaks the
  workspace limits. Reason: the nominal MPC does not know about the obstacles, so it keeps planning straight
  through them; the one-step filter only pushes back at the last moment. They fight every step, and the
  formation crawls along the obstacle boundary instead of planning around it. Even the exact one-step filter
  is 8-17x worse in forest and slalom. In open scenes (duck, over-the-posts) all methods are similar.
- **Careful with "CBF first step only".** It tracks almost as well as ours and solves in **half the time
  (31 vs 61 ms)**. What the full horizon buys is constraint satisfaction in tight scenes (stage9: 35 vs 429
  workspace violations; final error 7.9 vs 13 cm). Report it honestly. The paper's claim should be
  "prediction of the coupled constraints", not "tracking".
- Solve times: ours 61 ms; the baseline's NMPC without barriers 37 ms + QP 0.15 ms.

## E. Communication latency and packet loss (`fig_E_latency.png`)

**Question** (like the ADMM paper): what if each robot gets the commands late, or not at all?

**How.** Each robot has its own link from the coordinator: every command arrives d steps late (fixed), or
late by a random 0..D steps and lost with probability p, and the robot keeps the newest command it has (hold
last). Because the two robots can now execute *different* commands, the box is placed where the four palms
put it (least-squares rigid fit), and **strain** = how far a palm is from that fit, i.e. how hard the robots
pull the box apart (on hardware: tape and arm forces).

| case | advisor tracking RMS | max strain | ws_max | contact? |
|---|---|---|---|---|
| no delay | 4.1 cm | 0.1 mm | 1.0 | no |
| 100 ms | 4.1 cm | 0.3 mm | 1.1 | no |
| 200 ms | 4.5 cm | 0.6 mm | 2.0 | no |
| 300 ms | 9.7 cm | 2.6 mm | 6.7 | no |
| 500 ms | 20.8 cm | 12 mm | 38 | base 8 cm into an obstacle |
| random 0-200 ms, 50 % loss | 4.3 cm | 12 mm | 3.0 | no |
| random 0-1 s, 50 % loss (ADMM-paper level) | 11.4 cm | 49 mm | 55 | box and base contact |

**What it means.** The NMPC tolerates **up to ~200 ms** of fixed command delay, a random delay up to 0.5 s
without loss, or up to 0.2 s with 50 % loss, with almost no degradation (0.5 s random with 50 % loss already
gives a base contact). Beyond ~300 ms it starts to oscillate: it does not know about the delay,
so it over-corrects. The first symptom is the hands leaving their workspace, then contacts. The robots
disagree only by millimetres (strain) until the delay is large. On our setup (one PC, shared memory) the
real latency is a few ms, far from this limit. Note: on hardware the command monitor would stop the robots
long before ws_max = 38.

![E: latency](../deploy/robots/g1/log/coop_ablation/fig_E_latency.png)

## Mass: heavier box, unmodeled (`fig_mass.png`, `summary_mass.md`)

**Question.** The NMPC is kinematic and knows nothing about the box mass. How heavy can the box be?

Figure 8 (`stage10_eight`, 130 s, the hardware trajectory) in MuJoCo:

| box | completed | box tracking RMS | palm sag (command vs reached) | max tape force | lowest box (mean height error) |
|---|---|---|---|---|---|
| 2 kg | yes | 1.1 cm | 0.9 cm | 9 N | -0.1 cm |
| 4 kg | yes | 1.2 cm | 1.6 cm | 14 N | -0.3 cm |
| 6 kg | yes | 1.5 cm | 2.4 cm | 20 N | -0.5 cm |
| 8 kg | yes | 1.7 cm | 3.3 cm | 26 N | -0.8 cm |
| 10 kg | **no**: robot A's right wrist pitch (motor 27) over its 4.5 Nm safety limit while the box was put on the hands -> both robots Passive |

`advisor` (faster path, peak 0.31 m/s, which the walking robots cannot follow even with a light box: about 28 cm
RMS lag mid-path at 1.5 kg, recovered to 1 cm at the goal): 1.5, 3, 5 kg complete; **7.5 kg**: after 22 s
and 3.5 m a palm turned 24 deg against the box (the tape gave way) -> the **grasp monitor** stopped the NMPC
and the robots held the box; **10 kg**: robot B's left wrist pitch (motor 20) over 4.5 Nm after 3 s -> Passive.

**What it means.** The kinematic NMPC does not need the mass: up to **8 kg (5x the lab box) the tracking only
degrades from 1.1 to 1.7 cm**, because the policy absorbs the load. The palms sag (3.3 cm at 8 kg) and the
tape forces grow linearly. The limit is the **hardware**: the wrist pitch motors (4.5 Nm safety limit) and the
tape (30 N), and in both failures the safety layers stopped the robots cleanly. Good story for the paper.
Caveat: simulated tape and wrist torques. On hardware the box was 1.5-2 kg.

---

![Mass](../deploy/robots/g1/log/coop_ablation/fig_mass.png)

---

## Open points (your call)

1. **Horizon on the real robots**: a closed-loop MuJoCo comparison N = 10 vs 20 (the coordinator would need to
   load another `.so`), to see whether prediction helps once the robots lag.
2. The **3-robot** ablation (deferred, see memory) is still to do.
3. Nothing is committed. The worktree has the formulation options, `coop_ablation`, the scripts, the mass
   scenarios and their scenes. Tell me if you want it committed on `ablations_ral`.

## How to re-run

```bash
cd deploy/robots/g1
nmpc/ablation/run_ablations.sh build        # solver variants (build/abl/variants.txt), ~30 min
nmpc/ablation/run_ablations.sh run          # all --ideal ablations, ~3 h
nmpc/ablation/run_ablations_part2.sh        # baselines with the exact filter + horizon on obstacle scenes
python3 nmpc/ablation/summarize_ablations.py
simulate/scripts/coop_sim.sh mass_eight_6kg # one mass run (MuJoCo), then:
python3 nmpc/ablation/summarize_mass.py
```
