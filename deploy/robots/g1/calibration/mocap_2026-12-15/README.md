# Mocap calibration 2026-12-15 (9 cameras, all three rigid bodies re-created)

Cameras added (9 in all) and Motive recalibrated (wanding + ground plane). Markers had been removed by
a labmate, so G1_A, G1_B and Payload were re-created in Motive (new ids: Payload 98, G1_B 99, G1_A 100)
and all three offsets recalibrated with `scripts/coop_hw_calibrate.py`.

| Offset | Value | Recording | Checks |
|---|---|---|---|
| `torso_offset_a` | pos [0.0104, 0.0161, -0.2740], rpy_deg [0.13, -1.87, 96.40] | natnet 14:55:29, robot A facing **-y** | toe-heel 23.3 / 23.6 cm (a right-foot marker ~4 mm off); feet 0.7 cm / **2.57 deg** apart: average of both feet used, heading +-1.3 deg; sole tilt left 2.2, right 0.8 deg; live view: base 0.784 m, heading -84.4 deg |
| `torso_offset_b` | pos [0.0285, 0.0010, -0.2914], rpy_deg [-0.76, 0.42, 39.86] | natnet 14:55:29, robot B facing **+y** | toe-heel 23.3 / 23.3 cm; feet 0.9 cm / **2.92 deg** apart (robot B's right sole reads ~3 deg tilted, as on 12-11 and 12-13): average used, heading +-1.5 deg; live view: base 0.780 m, heading +94.1 deg |
| `payload_offset` | pos [-0.0604, 0.0002, -0.2401], rpy_deg [0.27, 0.33, -90.42] | natnet 15:04:37 | corners 59.6 x 38.8 cm, diagonals 0.2 cm, center marker 0.9 cm from their center; robot A's end at **+y** |

The rigid bodies are new, so the script asked which way each robot faces (A: -y, B: +y; they face each
other, B at y ~ 0, A at y ~ +0.9). Its foot check alone would have preferred A facing +y (left/right
legs nearly symmetric: weak evidence); the operator's answer was used. Robots 0.90 m apart, 1.5 deg
from facing each other squarely.

Open: the box's corner markers were 9 mm apart in height (12-13: 2 mm) and several soles read 2-3 deg
tilted: Motive's new ground plane may be ~1 deg off level (a "level" box would then be ~1 deg tilted).

Reproduce: `printf -- "-y\n+y\n" | scripts/coop_hw_calibrate.py <natnet 14-55-29>` (robots) and
`scripts/coop_hw_calibrate.py <natnet 15-04-37>` (payload), with the trimmed g1_ctrl logs gunzipped into
`log/deployment/` (the script finds them by time).

Files: `natnet_*.csv.gz` (the recordings), `velocity_*_{a,b}.csv.gz` (g1_ctrl logs trimmed to 30 s before
and 50 s after the robot recording), `calib_*.yaml` (all checks of each run).
