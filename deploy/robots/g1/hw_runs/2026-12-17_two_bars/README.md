# Hardware runs 2026-12-17 evening: two hanging bars, box turned -90 deg at the goal (stage8_two_bars)

Two G1s carry the box (strapped, heavier box) from room (-1.39, 0.75) toward room +x and -y (goal 3.12 m along the
walk and 0.9 m toward B's side, box heading -90 deg at the goal; no return). The reference is a straight timed path
to that goal; what the formation does around the bars is the barriers' reaction:
- Obstacle_4 hangs over the path between the robots (axis ~1.26-1.29 m, bottom ~1.13-1.16): the box ducks under it.
- Obstacle_3 hangs beside / across the path toward the goal, on B's side (axis 1.015 m, bottom 0.89: box and forearm
  height): the formation passes its end (B on its far side).
Each bar (as in stage 7): radius 0.125 m, 0.61 m long, Motive body made upright, markers on its +x end; the
coordinator makes 4 spheres per bar (the two bars share the solver's 6 obstacle slots), tracked every step.
NMPC: commit 0dc7059 = 52eda5f limits + the TRACE heading cost (3 - tr(R_ref^T R), first hardware use; no free
180 deg turns), policy v2.5. Robot A at room +y, robot B at room -y. Analysis: `doc/hardware_log.md` (2026-12-17).

## All runs

| Time | Walk | Result |
|---|---|---|
| 19:20:13 | 42 s (peak 0.145 m/s) | **stopped at t = 32 s by the command monitor** (A's left palm 35-36 deg from the carry pose): the real robots could not follow the blended turn at that speed (box 0.3 m and 23 deg behind, hand workspace -1.67); to catch up the NMPC turned A the other way (to walk diagonally, 0.3 + 0.3 m/s) and A's palm twisted. 75 ms later **A tripped to Passive**: left ankle pitch torque 48.2 > 45 Nm for 11 ms when the hold zeroed its walking command (0.30, 0.30, 0.07 -> 0) at once; shared stop -> B Passive too |
| 19:31, 19:32 | - | NO START: the box started 3.8 deg rotated (-87.8 vs -91.7 deg), which moves Obstacle_3 (2.2 m away) ~16 cm in the scenario frame, and Obstacle_4 had been moved 13 cm. Scenario re-measured from this start |
| 19:35:26 | 42 s | same command-monitor stop at t = 30 s (A's palm 36-37 deg; box 40 cm behind). Robots held, no trip (slower at the stop) |
| 19:53:43 | **75 s (peak 0.08 m/s)** | **completed**: 1007/1007 solves, box at the goal within 6 cm, no monitor events; ducked under Obstacle_4, passed Obstacle_3's end. But **B's arm touched Obstacle_3** at t ~ 58 s (the bar was pushed up to 6.3 cm): B's palm points stayed >= 17 cm from the bar (hand barrier >= +0.013), its elbows / upper arm, which the NMPC does not model, brushed it |

## Logs per run

| Run | Coordinator log | Robot logs (g1_ctrl, A / B) | Coordinator output |
|---|---|---|---|
| 19:20 | `hw_stage8_two_bars_2026-12-17_19-20-13` | `coop_2026-12-17_19-20-08_a`, `coop_2026-12-17_19-20-09_b` | `coop_hw_run_stage8_two_bars_2026-12-17_19-19-53.txt` |
| 19:31 | - (NO START) | `coop_2026-12-17_19-31-38_a`, `coop_2026-12-17_19-31-36_b` | `coop_hw_run_stage8_two_bars_2026-12-17_19-31-33.txt` |
| 19:32 | - (NO START) | `coop_2026-12-17_19-32-56_a`, `coop_2026-12-17_19-32-54_b` | `coop_hw_run_stage8_two_bars_2026-12-17_19-32-44.txt` |
| 19:35 | `hw_stage8_two_bars_2026-12-17_19-35-26` | `coop_2026-12-17_19-35-22_a`, `coop_2026-12-17_19-35-21_b` | `coop_hw_run_stage8_two_bars_2026-12-17_19-35-11.txt` |
| 19:53 | `hw_stage8_two_bars_2026-12-17_19-53-43` | `coop_2026-12-17_19-53-36_a`, `coop_2026-12-17_19-53-39_b` | `coop_hw_run_stage8_two_bars_2026-12-17_19-52-52.txt` |

Robot terminals: `g1_ctrl_{a,b}_2026-12-17_19-15-*.txt` (19:20 run, with the ankle trip), `..._19-28-*` (19:31-19:35),
`..._19-49-*` (19:53). (Other coop_* logs in log/deployment at 19:10, 19:39, 19:42, 19:45 are sims, not here.)
Scenario: `stage8_two_bars.yaml` here is the 19:53 version (walk 75 s, bars as measured from the 19:30 start); the
19:20 run had a 42 s walk and the bars measured from the ~19:00 start, 19:35 a 42 s walk with the 19:30 measurement.

Plots: gunzip into `deploy/robots/g1/log/{coop_nmpc,deployment}/`, copy the `.txt` into `log/terminal/`, then
`scripts/plot_coop_nmpc.py <run>.csv` and `scripts/plot_coop_walking.py <run>.csv`.
