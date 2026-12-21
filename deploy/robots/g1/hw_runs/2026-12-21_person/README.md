# Hardware runs 2026-12-21 17:31-17:48: the formation HOLDS the box while a PERSON walks around it (stage12_person)

Box held at room (0.004, 0.017), heading -89.2 deg (3 min hold). The person wears a 4-marker rigid body renamed in
Motive from Human_1 to **Obstacle_4** (markers ~1.39 m), tracked every step and modelled as a post of radius
**0.40 m** (sphere centre 0.98 m; clearances: box 0.68, hands 0.50, bases 0.70 m). The start-position check on the
person was disabled (tolerances 20 m / 2 m). Config as run: `stage12_person_17-31.yaml` (r 0.40).

| Time | Result |
|---|---|
| 17:31:01 | Ran 95 s (946 solves, median 64 ms); **stopped by the command monitor at t = 94.8-95.0 s**: robot A's forward command jumped +0.25 -> -0.30 m/s in one step (limit 0.5) three cycles in a row -> NMPC stopped, robots stood holding the box. No trips, no mocap loss |

What happened:
- Six approaches (t ~ 20, 40, 55-60, 70, 80, 86-95 s), toward the box, robot A's side, robot B, the box, then
  **directly behind robot A on the A-B line**. Closest: 0.60 m from the box (t ~ 80 s, box barrier -0.16) and
  **0.55 m from A** (t ~ 92 s, A's base barrier -0.19, later A's right-hand workspace -0.29).
- **The person moved at 0.2-0.4 m/s, peaks 0.65 m/s** - faster than planned (<= 0.1) and than the robots can retreat
  (~0.16 m/s: 0.3 m/s command cap x ~55%). Every approach pushed into a safety zone (h < 0); the robots' sideways
  commands saturated at +-0.3 during each approach. The box moved up to 0.47 m from its start and returned between
  approaches.
- Behind A on the A-B line the only way out is the whole formation moving toward B (B walking backward) against the
  hold reference; with barriers violated the 4-iteration NMPC's plans flipped between "A forward" and "A backward"
  (+0.30 / -0.26 / +0.22 / -0.30 within 1.5 s) -> the monitor stop. The monitor worked as intended.
- **Robot A's right wrist roll reached 1.755 rad (limit 1.775: 0.02 margin)** at robot-log t ~ 84.6 s (~80 s in the
  run, the approach to 0.60 m from the box) and was above 1.65 for ~1 s in total. B's peak 1.47.
- Solves normal throughout (10 over 100 ms, the periodic spikes).

Lessons: the person must move slower than the robots can retreat (<= ~0.1 m/s) and stop short of the clearances;
avoid standing directly behind a robot on the A-B line. Fast intrusions drive A's right wrist to its limit (as on
12-18). Next: radius 0.60 (reaction starts earlier: box 0.88, hands 0.70, bases 0.90 m).

## 17:37-17:48: radius 0.60 (config `stage12_person_17-40_17-46.yaml`: sphere centre 0.77 m = markers ~1.39 - 0.02 - 0.60)

| Time | Result |
|---|---|
| 17:37 | NO START: Obstacle_4 NOT TRACKED at RB + A (momentary dropout; tracked again right after) |
| 17:40:09 | Ran 16 s. Person approached to ~0.7 m of the box at up to 0.3 m/s; the sphere centre (0.77 m) sits **below** the box (0.85 m), so the NMPC escaped **upward**: box 0.86 -> 0.914 m, robot B's right palm target 0.88 -> **1.0002 m** (B's right-hand workspace barrier -0.61). The coordinator's last-line sanity check rejects any hand coordinate > 1.0 m ("BUG: invalid command ... > 1 m") and stopped; robots stood. A false alarm (no NaN, solves normal) but an inconsistency: the command monitor allows palm z up to 1.10 m; g1_ctrl has the same 1.0 m check |
| 17:44 | NO START: Obstacle_4 NOT TRACKED at RB + A. Person tracking measured: Obstacle_4 advanced 26,197 bridge frames while the robots advanced 45,324 (**tracked ~58 % of the time**) |
| 17:46:30 | Ran 98.8 s, several approaches at 0.25-0.4 m/s. Last one straight at the box from 1.5 m at ~0.35 m/s to 0.74 m (box barrier -0.26): the NMPC lifted the box 0.84 -> 0.91 m and **rolled it -1 -> +13 deg in 0.6 s** (A's left palm target to 0.99 m, A's turn command at the -0.8 rad/s cap). Raising A's left hand turns A's right wrist roll toward its limit: **1.43 -> 1.776 rad in ~0.5 s -> SAFETY: motor 26 position 1.776 outside [-1.775, 1.775] -> Passive; shared stop -> B Passive** (gantries) |

Lessons (person experiment):
- With the person's sphere **below** the box, the NMPC's escape from a fast intrusion is to lift and roll the box; the
  roll raises a left hand and drives that robot's right wrist roll to its 1.775 rad limit (A: 1.755 at 17:31, trip at
  17:46). Put the sphere centre at or **above** the box (markers higher, or a smaller r), and/or bound the box
  roll/pitch in the NMPC.
- The person must move slower than the robots can retreat (<= ~0.1 m/s; they moved 0.25-0.65 m/s).
- The person's rigid body was tracked only ~58 % of the time (two NO STARTs; stale positions during dropouts):
  re-make it with markers high and visible.
- The hand sanity check (1.0 m) is tighter than the command monitor's palm height limit (1.10 m).

Logs: coordinator `hw_stage12_person_2026-12-21_17-31-01` (+ `_layout`, `_obstacles`), robots `coop_2026-12-21_17-30-57_a`,
`coop_2026-12-21_17-30-56_b`, output `coop_hw_run_stage12_person_2026-12-21_17-30-48.txt`, terminals
`g1_ctrl_{a,b}_2026-12-21_17-23-*.txt`. Plots `hw_stage12_person_17-31_plot.png`, `_17-40_plot.png`, `_17-46_plot.png` (`plot_person.py <run.csv> <out.png> "<title>"`):
top view with the person's path coloured by time, distances, person speed, lowest barrier, walking commands.

More logs: 17:40 `hw_stage12_person_2026-12-21_17-40-09`, robots `coop_2026-12-21_17-40-02_a`, `_17-40-03_b`, output
`coop_hw_run_stage12_person_2026-12-21_17-39-55.txt`; 17:46 `hw_stage12_person_2026-12-21_17-46-30`, robots
`coop_2026-12-21_17-46-25_a`, `_17-46-26_b`, output `..._17-46-19.txt`; NO STARTs `..._17-37-31.txt`, `..._17-44-49.txt`;
terminals `g1_ctrl_{a,b}_2026-12-21_17-35-*.txt` (with A's 17:48:09 SAFETY line).
