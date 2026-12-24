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
