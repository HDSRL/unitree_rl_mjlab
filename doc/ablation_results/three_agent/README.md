# Three-agent extension (3 G1s, triangular board)

Same centralized kinematic CBF-NMPC, extended to R robots (`formulation/g1_coop_nmpc_formulation_n.cpp --robots 3`,
nx = 27R+12 = 93, nu = 15R+6 = 51). Board: equilateral triangle, inradius 0.36 m, 1.5 kg; one robot per edge,
two taped palms each. Closed loop in MuJoCo: three walking G1s on the RL WBC policy (g1_ctrl3, one network namespace each),
coordinator `g1_coop3_sim` (sim only), same command and grasp monitors as the two-robot runs.

## Solve times (ideal loop, same machine, single BLAS thread)

| robots | horizon | median | p95 | max | real time at 10 Hz? |
|---|---|---|---|---|---|
| 2 | N=20 | 60 ms | - | - | yes |
| 3 | N=20 | 152 ms | 261 ms | 352 ms | no |
| 3 | N=10 | 37-50 ms | - | - | yes |

The closed-loop runs below use N = 10 (1.0 s horizon).

## Closed loop (MuJoCo, three walking G1s)

| scenario | NLPs solved | solve median / p95 / max | payload RMS / max error | final error | max tilt | max tape force |
|---|---|---|---|---|---|---|
| figure 8 (1.0 x 2.9 m, 120 s, heading fixed) | 1300/1300 | 43 / 52 / 86 ms | 1.5 / 3.8 cm | 2.0 cm | 0.6 deg | 9.3 N |
| three posts, 9 m (r = 0.20 m, alternating at y = +-0.95 m) | 750/750 | 43 / 51 / 73 ms | 7.5 / 21 cm | 0.4 cm | 0.7 deg | 8.4 N |

Posts: the closest the board came to a post surface was 6.8 cm, and the closest a pelvis centre came was 24.6 cm. The larger RMS
error comes from the board falling behind the moving reference while it went around the posts (CBFs active); it catches up
once past them. No monitor stops, no tape tears, no drops.

## What did not work (for the record)

- Figure 8 with the heading tangent to the path: at 34 s one robot was commanded -0.8 rad/s while the others turned at about 0,
  because the walking policy lags in turning. The tape tore and a grasp was lost. With the heading fixed, the run completed.
- The two-robot slalom poles (almost on the path): the NMPC lifted and tilted the large triangle over a pole (15 deg tilt at 20 s).
  A grasp was then lost at 25 s. The posts course above leaves room for the triangle.

Videos: `videos/tri_eight_2x.mp4`, `videos/tri_posts_2x.mp4` (rendered offline from the simulator state, 2x speed).

## Heavy payload in clutter (advisor request, 2026-12-25)

Course `tri_clutter_<M>kg.yaml`: 10 m straight in 110 s, board heading fixed. Three inner posts (true radius 0.15 m) sit 0.65 m
off the path on alternating sides (true surface 0.50 m from the path), so the team has to step about 0.3-0.45 m sideways
around each. An outer post (true radius 0.20 m) stands opposite each one, at 1.90 m. As in the random-forest comparison, the
CBF radii are the true radii + 0.08 m (the arms are not in the CBF model). Solver: N = 10, palm limit 15 deg, turn-rate
limit 0.5 rad/s per step (the final-comparison settings). The NMPC is kinematic, so the payload mass is not modelled.
Clearance = true minimum distance between any robot body or the board and any post, from the saved simulator state
(MuJoCo collision detection; physical_clearance.py).

| board mass | run | result | NLPs | solve median / p95 / max | payload RMS / max error | final | max tilt | max tape force | clearance |
|---|---|---|---|---|---|---|---|---|---|
| 8 kg | 1 | completed | 1200/1200 | 42 / 76 / 131 ms | 16.6 / 55.5 cm | 2.0 cm | 17.5 deg | 16.9 N | 10.8 cm |
| 8 kg | 2 | completed | 1200/1200 | 42 / 77 / 127 ms | 16.9 / 54.7 cm | 1.6 cm | 16.9 deg | 16.6 N | 11.0 cm |
| 10 kg | 1 | completed | 1200/1200 | 43 / 77 / 129 ms | 18.4 / 54.6 cm | 1.6 cm | 17.2 deg | 22.9 N | 11.1 cm |
| 10 kg | 2 | stopped at 15 s | 147 | 42 / - / 111 ms | - | - | - | - | - |

- **8 kg works (2/2).** No contact, no monitor stops, no tape tears (tear limit 30 N).
- **10 kg is at the robots' limit (1/2 here).** Run 2 stopped before the first post: robot A's left ankle pitch reached
  45.7 Nm, over the 45 Nm safety limit, so the safety check sent it to Passive (and the shared stop sent all three). The
  same ankle trip stopped the 10 kg figure 8 (`sim3_tri_eight_10kg`, robot B, 46.1 Nm). Board tracking was fine until the
  trip in every case: the limit is the walking policy's ankle torque under load, not the NMPC.
- The RMS error is mostly the planned detour: in the ideal loop (perfect tracking of the commands) the same course gives
  9 cm RMS / 38 cm max. The heavy board adds lag. The ~17 deg peak tilt is the physical board on the palms, not the
  commanded palm orientation (limited to 15 deg).
- Course design notes. With the posts at 0.55 m and no inflation, robot B's shoulder (not in the CBF model) entered a post
  by 4.7 cm in an 8 kg run, so the radii were inflated by 0.08 m. With the inflated posts at 0.55 m and 2.5 m apart, the
  ideal loop showed the hand-workspace barrier failing as the team swapped sides between posts (four IPOPT iterations
  per step), so the posts were moved to 0.65 m and 3 m apart.

Videos: `videos/tri_clutter_8kg_2x.mp4` (8 kg, run 1), `videos/tri_clutter_10kg_2x.mp4` (10 kg, run 1). Logs: `logs/sim3_tri_clutter_*.csv`,
`logs/sim3_tri_eight_10kg_*.csv`.
