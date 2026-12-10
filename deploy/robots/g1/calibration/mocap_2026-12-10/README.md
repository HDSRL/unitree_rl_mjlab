# Mocap calibration, 2026-12-10

The data behind the offsets in `config/mocap.yaml` (`torso_offset_a`, `torso_offset_b`,
`payload_offset`), trimmed to the calibration window (+-10 s) and the columns the calibration uses.
The full logs (ignored by git): `log/mocap/mocap_2026-12-10_15-08-27.csv` and
`log/deployment/velocity_2026-12-10_14-36-05_a.csv`, `..._14-36-21_b.csv`.

## Setup

- Two G1s (v2.5 policy, Velocity), standing still, hands in the carry pose (d-pad up), the box
  (0.59 x 0.385 x 0.165 m) held on the four palms with a Velcro strap, nobody touching.
- OptiTrack (Motive, Z up), VRPN 120 Hz, rigid bodies `G1_A` (robot a), `G1_B` (robot b) on the
  torsos, `Payload` with its pivot at the center of the box's top face. The rigid bodies were created
  aligned with the room, not with the robots (hence the ~90 deg yaws below).
- Robots facing each other along the room's y axis, 1.082 m apart (torso to torso).
- Window: 15:08:35-15:10:35 (PC clock), 120 s.

## Reproduce

```bash
cd deploy/robots/g1
D=calibration/mocap_2026-12-10
python3 scripts/coop_hw_mocap_calibrate.py $D/mocap_2026-12-10_15-08-27.csv.gz \
    $D/velocity_2026-12-10_14-36-05_a.csv.gz $D/velocity_2026-12-10_14-36-21_b.csv.gz 15:08:35 15:10:35
python3 scripts/coop_hw_mocap_quality.py $D/mocap_2026-12-10_15-08-27.csv.gz 15:08:35 15:10:35
```

## Result

```
torso_offset_a: {pos: [-0.0172, -0.0199, -0.2644], rpy_deg: [0.28, 1.60, -85.15]}
torso_offset_b: {pos: [-0.0200, 0.0188, -0.2883], rpy_deg: [-0.19, 3.30, 90.71]}
payload_offset: {pos: [0.0000, 0.0000, -0.2225], rpy_deg: [0.00, 0.00, -87.30]}
```

- Palms (forward kinematics) on the box's grasp points after the fit: within 0.7 cm (A), 0.3 cm (B).
  Palm spacing from the robots' FK 26.3 / 26.5 cm (NMPC: 26.0).
- Independent check, pelvis height above the floor, mocap chain vs the feet: 0.793 vs 0.785 m (A),
  0.788 vs 0.786 m (B): the vertical chain (Motive floor, Payload pivot on the top face, 0.2225 m to
  the palm plane) holds.
- In each robot's own frame (for a tape check), the G1_x pivot is above the torso_link point (the
  waist joint, on the centerline, 4.4 cm above the pelvis origin, ~0.83 m above the floor):
  A: 26.4 cm up, 2.6 cm behind, 2.1 cm to its left; B: 28.6 cm up, 3.5 cm behind, 2.2 cm to its right.
  More than ~2 cm off, or a wrong side, means the calibration or a rigid body is wrong.

## Stream quality in this window

- G1_A, G1_B: 116 new poses/s, no gap over 25 ms, nothing rejected, noise 0.1 mm / 0.03 deg.
- Payload: 113 poses/s, 5 dropouts over 50 ms (longest 1.06 s at 15:10:23), 446 one-frame
  orientation spikes (10-60 deg; 244 the coordinator's jump rule would reject). Its markers are all
  on the flat top face: improve the layout (one marker raised or on a side, asymmetric) before runs
  with the NMPC; a dropout over 0.3 s stops a run. The calibration drops these outliers (3 deg /
  1 cm from the median) before averaging.
