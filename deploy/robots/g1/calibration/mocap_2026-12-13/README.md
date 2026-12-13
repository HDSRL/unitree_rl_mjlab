# Mocap calibration 2026-12-13 (all three rigid bodies re-created in Motive)

G1_A's torso markers had been removed; G1_A, G1_B and Payload were re-created in Motive (new ids 89,
90, 91), so all three offsets were recalibrated with `scripts/coop_hw_calibrate.py`.

| Offset | Value | Recording | Checks |
|---|---|---|---|
| `torso_offset_a` | pos [0.0032, -0.0133, -0.2727], rpy_deg [-0.60, -0.17, 2.32] | natnet 14:23:03, robot A facing **-y** | toe-heel 23.4 / 23.4 cm; feet agree 1.1 cm / 1.65 deg; base 0.785 m, heading -91.2 deg, tilt 1.12 deg (IMU 1.00) |
| `torso_offset_b` | pos [0.0138, -0.0179, -0.2891], rpy_deg [0.06, 2.18, -11.94] | natnet 14:33:09, robot B facing **+y** | toe-heel 23.2 / 23.5 cm; feet 0.7 cm / **2.37 deg** (robot B's legs, as on 2026-12-11: right sole reads 3 deg tilted); average used, heading +-1.2 deg; base 0.785 m, heading +91.5 deg, tilt = IMU |
| `payload_offset` | pos [-0.0031, 0.0043, -0.2517], rpy_deg [0.01, 0.12, -92.04] | natnet 14:35:10 | corners 60.1 x 39.1 cm, diagonals 0.7 cm, center marker 0.9 cm from their center; robot A's end at **+y** |

The rigid bodies were re-created with new axes, so the old offsets could not tell which way the robots
face: the script asked (G1_A: -y, G1_B: +y; they face each other). Reproduce:
`echo 2 | scripts/coop_hw_calibrate.py <natnet 14-23-03>` (robot A), `echo +y | ... <natnet 14-33-09>`
(robot B), `... <natnet 14-35-10>` (payload), with the trimmed g1_ctrl logs gunzipped into
`log/deployment/` (the script finds them by time).

Files: `natnet_*.csv.gz` (the recordings), `velocity_*_{a,b}.csv.gz` (g1_ctrl logs trimmed to the
recordings), `calib_*.yaml` (all checks of each run).

Open: robot B's heading (+-1.2 deg) and robot A's are fine for hold and lift; confirm with a straight
walk before walking with the box. Check the box's A / B labels: robot A's end was at +y.
