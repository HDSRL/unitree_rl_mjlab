# Mocap calibration 2026-12-11 (from floor markers)

The values in `config/mocap.yaml` since 2026-12-11. No box on the hands and no assumed grasp: each
robot from its feet, the box from its corners and center marker. Method: `doc/coop_nmpc.md`
(Calibration) and `scripts/coop_hw_calibrate.py`.

| Offset | Value | From | Checks |
|---|---|---|---|
| `torso_offset_a` | pos [-0.0104, 0.0048, -0.2730], rpy_deg [0.12, 1.84, -79.25] | robot A standing in Velocity 14:25-14:35, foot markers read in the Motive GUI (`marks.yaml`) | feet agree 0.9 cm, **3.0 deg** (left -77.8, right -80.8): heading +-3 deg; FK feet vs markers 0.6 cm RMS |
| `torso_offset_b` | pos [0.0153, 0.0084, -0.2898], rpy_deg [-0.23, 3.36, 93.67] | robot B standing in Velocity, NatNet 15:04:13 (`calib_15-04-13.yaml`) | feet agree 0.7 cm, 1.8 deg; FK feet vs markers 0.4 cm RMS |
| `payload_offset` | pos [0.0002, -0.0009, -0.2520], rpy_deg [-0.14, -0.09, -86.61] | box on the floor, NatNet 15:19:44 (`calib_15-19-44.yaml`) | corners 59.8 x 39.3 cm, diagonals 0.9 cm, center marker 0.5 cm from the corners' center; robot A's end at +y (corner marker 209551 side) |

Before (box on the palms, assumed grasp points): `calibration/mocap_2026-12-10/`. On the same robot
data those offsets put the feet 3.4 cm (A) / 4.1 cm (B) RMS from where the floor markers were.

Physical sanity (2026-12-11): both torso_links 0.831 m above the floor; bases (pelvis) 0.785 m above
the floor and within 0.8 cm of the feet's middle; robots facing each other (-91 / +87 deg); payload
frame 25.2 cm below the Payload pivot (2.9 cm marker + 8.25 cm half box + 14 cm palm plane).

## Files

- `natnet_2026-12-11_15-04-13.csv.gz`: robot B's recording (NatNet: loose markers + rigid bodies).
  With `log/deployment/velocity_2026-12-11_15-00-07_b.csv` in place (here trimmed:
  `velocity_2026-12-11_15-00-07_b.csv.gz`, gunzip it there), `coop_hw_calibrate.py` on the
  gunzipped NatNet file reproduces `calib_15-04-13.yaml`.
- `natnet_2026-12-11_15-19-44.csv.gz`: the box's recording; `coop_hw_calibrate.py` on it
  (gunzipped) reproduces `calib_15-19-44.yaml` (no robot log needed).
- Robot A: `marks.yaml` (the 4 foot markers read in the Motive GUI; the left toe z given as 0.2307
  was taken as 0.02307), `mocap_2026-12-11_14-22-33.csv.gz` (VRPN recorder, trimmed to
  14:25:08-14:27:30) and `velocity_2026-12-11_14-25-08_a.csv.gz` (trimmed the same). Computed with
  the first, typed-in version of the foot calibration (same math as `coop_hw_calibrate.py`, which
  now finds the markers itself); the trimmed data gives the same offset within 0.1 mm / 0.01 deg.
- `calib_*.yaml`: everything each run checked (their `recording` paths point to `log/mocap/`).

## Open

- Robot A's heading (+-3 deg): confirm with a straight walk, or redo robot A with
  `coop_hw_calibrate.py` (markers placed exactly), before walking with the box.
- Label the box ends: robot A's end was at +y (the corner with marker 209551).
