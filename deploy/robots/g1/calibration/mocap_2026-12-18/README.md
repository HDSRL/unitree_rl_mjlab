# Mocap calibration 2026-12-18

Recording `log/mocap/natnet_2026-12-18_11-34-28.csv` (20 s), tool `scripts/coop_hw_calibrate.py`.

- **Payload** (box markers moved): box flat on the floor, a marker at each bottom corner. `calib_11-34-28.yaml`:
  `payload_offset: {pos: [-0.0619, -0.0025, -0.2404], rpy_deg: [-0.19, -0.16, -91.40]}`, 0.3 cm / 1.2 deg from
  the 2026-12-15 value. A's end at room +y, checked against the labels on the box.
- **G1_A** (re-created in Motive after a marker came off): robot A standing in Velocity, facing room -y, 4 floor
  markers at its feet. The tool could not tell the facing (new body) and its prompt was not answered in the
  recording run, so A is not in `calib_11-34-28.yaml`. Facing -y (option 2): left foot pos [0.0187, -0.0145, -0.2841]
  rpy [-0.70, -0.47, 22.71], right foot pos [0.0117, -0.0169, -0.2824] rpy [-0.60, -0.56, 18.91]: 0.8 cm / 3.8 deg
  apart (over the tool's 2 deg; left sole 2.4 deg tilted, probably a marker off the edge middle). The user accepted
  the AVERAGE: `torso_offset_a: {pos: [0.0152, -0.0157, -0.2833], rpy_deg: [-0.65, -0.52, 20.81]}` (heading +-2 deg).
  Check with the live viewer: A base 0.782 m, tilt 1.2 deg.
- **G1_B**: unchanged (not in Velocity during the recording); 2026-12-15 offset kept.
