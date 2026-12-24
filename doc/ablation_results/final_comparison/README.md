# Final comparison on random forests (closed loop)
Setup: MuJoCo, two G1s on the v2.5 policy, taped 1.5 kg box, the coordinator with all safety monitors. 20 random layouts of the forest's 14 pillars (same path, goal, timing). The CBFs of both methods see every pillar 8 cm wider (arms are not in the CBF model); the sim keeps the true pillars. Both methods: palm-orientation limit theta_max and the turn-rate limit |dwz| <= 0.5 rad/s per step (the command monitor allows 0.6). Success = final error < 15 cm, no safety stop or hold, the run not cut short, no real contact (true robot and box geometry vs the true pillars, MuJoCo collision detection on the saved states).
Stage 1, theta_max = 15 deg (layouts 1-20): **13/20** successes, mean RMS of the successes 23.3 cm
Stage 1, theta_max = 20 deg (layouts 1-20): **11/20** successes, mean RMS of the successes 19.5 cm

**Chosen: theta_max = 15 deg.**

## Stage 1 (ours only, layouts 1-20)
| setting | layout | success | RMS m | final err m | true clearance m | rejected cmds | result |
|---|---|---|---|---|---|---|---|
| _p15dwz | 1 | False | 0.209 | 0.017 | -0.014 | 0 | contact -1.4 cm (a_right_shoulder_yaw_link) |
| _p15dwz | 2 | True | 0.132 | 0.007 | 0.042 | 0 | success |
| _p15dwz | 3 | True | 0.122 | 0.009 | 0.027 | 0 | success |
| _p15dwz | 4 | True | 0.421 | 0.010 | 0.012 | 0 | success |
| _p15dwz | 5 | True | 0.389 | 0.011 | 0.048 | 0 | success |
| _p15dwz | 6 | False | 0.278 | 0.015 | -0.029 | 0 | contact -2.9 cm (a_right_elbow_link) |
| _p15dwz | 7 | True | 0.124 | 0.007 | 0.035 | 0 | success |
| _p15dwz | 8 | True | 0.135 | 0.012 | 0.056 | 0 | success |
| _p15dwz | 9 | True | 0.233 | 0.011 | 0.042 | 0 | success |
| _p15dwz | 10 | False | 0.421 | 0.008 | -0.057 | 0 | contact -5.7 cm (a_right_elbow_link) |
| _p15dwz | 11 | True | 0.414 | 0.010 | 0.024 | 0 | success |
| _p15dwz | 12 | False | 0.213 | 0.936 | 0.027 | 0 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p15dwz | 13 | False | 0.545 | 0.012 | 0.036 | 0 | monitor: t = 50.4 s: COMMAND NOT SENT: robot B vy jumps -0.29 -> 0.30 in one step (held, then continued) |
| _p15dwz | 14 | False | 0.176 | 0.011 | -0.002 | 0 | contact -0.2 cm (b_right_shoulder_yaw_link) |
| _p15dwz | 15 | True | 0.145 | 0.009 | 0.003 | 0 | success |
| _p15dwz | 16 | True | 0.130 | 0.016 | 0.020 | 0 | success |
| _p15dwz | 17 | False | 0.254 | 0.739 | 0.010 | 0 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p15dwz | 18 | True | 0.313 | 0.006 | 0.011 | 0 | success |
| _p15dwz | 19 | True | 0.251 | 0.009 | 0.056 | 0 | success |
| _p15dwz | 20 | True | 0.216 | 0.013 | 0.002 | 0 | success |
| _p20dwz | 1 | False | 0.203 | 0.013 | -0.018 | 0 | contact -1.8 cm (a_right_shoulder_yaw_link) |
| _p20dwz | 2 | True | 0.129 | 0.011 | 0.047 | 0 | success |
| _p20dwz | 3 | True | 0.116 | 0.009 | 0.028 | 0 | success |
| _p20dwz | 4 | False | 0.399 | 1.232 | 0.015 | 0 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p20dwz | 5 | False | 0.297 | 0.006 | -0.033 | 0 | contact -3.3 cm (a_right_shoulder_yaw_link) |
| _p20dwz | 6 | False | 0.256 | 0.012 | -0.025 | 0 | contact -2.5 cm (a_right_shoulder_yaw_link) |
| _p20dwz | 7 | True | 0.141 | 0.009 | 0.045 | 0 | success |
| _p20dwz | 8 | True | 0.135 | 0.003 | 0.059 | 0 | success |
| _p20dwz | 9 | True | 0.232 | 0.012 | 0.041 | 0 | success |
| _p20dwz | 10 | False | 0.406 | 0.005 | -0.044 | 0 | contact -4.4 cm (a_right_shoulder_yaw_link) |
| _p20dwz | 11 | False | 0.319 | 0.637 | 0.025 | 0 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p20dwz | 12 | True | 0.419 | 0.003 | 0.034 | 0 | success |
| _p20dwz | 13 | False | 0.216 | 0.550 | -0.128 | 0 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p20dwz | 14 | True | 0.197 | 0.008 | 0.018 | 0 | success |
| _p20dwz | 15 | True | 0.143 | 0.013 | 0.023 | 0 | success |
| _p20dwz | 16 | True | 0.131 | 0.007 | 0.017 | 0 | success |
| _p20dwz | 17 | True | 0.272 | 0.020 | 0.021 | 0 | success |
| _p20dwz | 18 | False | 0.201 | 0.509 | -0.193 | 0 | joint-limit trip -> Passive (robot B: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p20dwz | 19 | True | 0.225 | 0.013 | 0.038 | 0 | success |
| _p20dwz | 20 | False | 0.215 | 0.012 | -0.023 | 0 | contact -2.3 cm (a_right_elbow_link) |

## Stage 2 (the reported result: new layouts 21-40, both methods, same limits)
- Successes: **ours 15/20**, CBF-QP only 2/20
- Commands rejected by a robot (a frozen robot), all runs in this table: 0 (ours 0, CBF-QP 0)
- CBF-QP runs: `final2` = the rerun with the robot-side hand-position check at 1.2 m in simulation (in the first CBF-QP run a 1.0 m check froze robots in 11 layouts: 22, 23, 24, 26, 28, 29, 30, 32, 33, 37, 39; that run's table is kept in stage2_first_qponly_run.csv / README_first_qponly_run.md and its robot logs in robot_logs/qponly_final_first_run/)
- Payload RMS lower for ours in **20/20** layouts
- Where both succeed (2): ours 15.5 +- 2.5 cm, CBF-QP only 62.0 +- 1.5 cm
- Wilcoxon signed-rank on the RMS of all 20 layouts (ours < CBF-QP only): p = 9.5e-07
- Reruns (simulation infrastructure, not the controller; the newest run of each is used, the first one is kept in the logs): ours layout 25 (the simulator did not load the scene at start: no payload box, a knee joint read 0 -> Passive before anything moved) and ours layout 32 (simulated mocap lost robot A for 0.3 s, the measurement monitor stopped the run).

Failure reasons:

- ours: layout 25: did not reach the goal (1.2 m short); layout 27: contact -2.0 cm (a_right_elbow_link); layout 28: joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]); layout 35: contact -4.2 cm (a_right_shoulder_yaw_link); layout 38: contact -3.2 cm (a_right_shoulder_yaw_link)
- CBF-QP only: layout 21: did not reach the goal (7.4 m short); layout 22: monitor: t = 39.0 s: COMMAND NOT SENT: robot B vy jumps 0.22 -> -0.30 in one step; layout 23: did not reach the goal (2.2 m short); layout 24: monitor: t = 43.4 s: COMMAND NOT SENT: robot B vy jumps 0.25 -> -0.30 in one step; layout 25: did not reach the goal (2.0 m short); layout 26: monitor: t = 54.2 s: COMMAND NOT SENT: robot B vy jumps 0.24 -> -0.30 in one step; layout 27: did not reach the goal (9.2 m short); layout 28: monitor: t = 48.9 s: COMMAND NOT SENT: robot B vy jumps 0.22 -> -0.30 in one step; layout 29: monitor: t = 59.8 s: COMMAND NOT SENT: robot B vy jumps 0.25 -> -0.30 in one step; layout 30: did not reach the goal (8.6 m short); layout 32: monitor: t = 47.7 s: COMMAND NOT SENT: robot B vy jumps 0.21 -> -0.30 in one step; layout 33: monitor: t = 56.3 s: COMMAND NOT SENT: robot B vy jumps 0.22 -> -0.30 in one step; layout 34: did not reach the goal (4.0 m short); layout 35: did not reach the goal (7.1 m short); layout 37: monitor: t = 58.6 s: COMMAND NOT SENT: robot B vy jumps 0.22 -> -0.29 in one step; layout 38: did not reach the goal (6.9 m short); layout 39: monitor: t = 47.0 s: COMMAND NOT SENT: robot B vy jumps 0.25 -> -0.30 in one step; layout 40: did not reach the goal (4.7 m short)

| layout | method | run | success | RMS m | final err m | true clearance m | rejected cmds | result |
|---|---|---|---|---|---|---|---|---|
| 21 | ours | _final | True | 0.428 | 0.010 | 0.023 | 0 | success |
| 21 | qponly | _final2 | False | 4.787 | 7.400 | 0.085 | 0 | did not reach the goal (7.4 m short) |
| 22 | ours | _final | True | 0.251 | 0.010 | 0.002 | 0 | success |
| 22 | qponly | _final2 | False | 2.255 | 4.870 | 0.020 | 0 | monitor: t = 39.0 s: COMMAND NOT SENT: robot B vy jumps 0.22 -> -0.30 in one step |
| 23 | ours | _final | True | 0.209 | 0.007 | 0.030 | 0 | success |
| 23 | qponly | _final2 | False | 1.688 | 2.178 | 0.054 | 0 | did not reach the goal (2.2 m short) |
| 24 | ours | _final | True | 0.242 | 0.009 | 0.033 | 0 | success |
| 24 | qponly | _final2 | False | 0.602 | 1.796 | 0.024 | 0 | monitor: t = 43.4 s: COMMAND NOT SENT: robot B vy jumps 0.25 -> -0.30 in one step |
| 25 | ours | _final | False | 0.669 | 1.212 | 0.001 | 0 | did not reach the goal (1.2 m short) |
| 25 | qponly | _final2 | False | 1.253 | 2.006 | 0.061 | 0 | did not reach the goal (2.0 m short) |
| 26 | ours | _final | True | 0.257 | 0.013 | 0.007 | 0 | success |
| 26 | qponly | _final2 | False | 3.358 | 6.856 | 0.029 | 0 | monitor: t = 54.2 s: COMMAND NOT SENT: robot B vy jumps 0.24 -> -0.30 in one step |
| 27 | ours | _final | False | 0.345 | 0.009 | -0.020 | 0 | contact -2.0 cm (a_right_elbow_link) |
| 27 | qponly | _final2 | False | 6.112 | 9.237 | 0.100 | 0 | did not reach the goal (9.2 m short) |
| 28 | ours | _final | False | 0.173 | 0.473 | -0.102 | 0 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| 28 | qponly | _final2 | False | 0.663 | 1.743 | 0.045 | 0 | monitor: t = 48.9 s: COMMAND NOT SENT: robot B vy jumps 0.22 -> -0.30 in one step |
| 29 | ours | _final | True | 0.335 | 0.021 | 0.009 | 0 | success |
| 29 | qponly | _final2 | False | 4.698 | 8.612 | 0.014 | 0 | monitor: t = 59.8 s: COMMAND NOT SENT: robot B vy jumps 0.25 -> -0.30 in one step |
| 30 | ours | _final | True | 0.585 | 0.008 | 0.008 | 0 | success |
| 30 | qponly | _final2 | False | 5.759 | 8.600 | 0.017 | 0 | did not reach the goal (8.6 m short) |
| 31 | ours | _final | True | 0.130 | 0.011 | 0.022 | 0 | success |
| 31 | qponly | _final2 | True | 0.605 | 0.071 | 0.042 | 0 | success |
| 32 | ours | _final | True | 0.177 | 0.013 | 0.021 | 0 | success |
| 32 | qponly | _final2 | False | 0.847 | 2.344 | 0.025 | 0 | monitor: t = 47.7 s: COMMAND NOT SENT: robot B vy jumps 0.21 -> -0.30 in one step |
| 33 | ours | _final | True | 0.227 | 0.014 | 0.005 | 0 | success |
| 33 | qponly | _final2 | False | 1.046 | 2.123 | 0.046 | 0 | monitor: t = 56.3 s: COMMAND NOT SENT: robot B vy jumps 0.22 -> -0.30 in one step |
| 34 | ours | _final | True | 0.341 | 0.012 | 0.027 | 0 | success |
| 34 | qponly | _final2 | False | 2.462 | 4.035 | 0.056 | 0 | did not reach the goal (4.0 m short) |
| 35 | ours | _final | False | 0.289 | 0.009 | -0.042 | 0 | contact -4.2 cm (a_right_shoulder_yaw_link) |
| 35 | qponly | _final2 | False | 4.490 | 7.113 | 0.058 | 0 | did not reach the goal (7.1 m short) |
| 36 | ours | _final | True | 0.180 | 0.004 | 0.036 | 0 | success |
| 36 | qponly | _final2 | True | 0.636 | 0.058 | 0.061 | 0 | success |
| 37 | ours | _final | True | 0.173 | 0.015 | 0.035 | 0 | success |
| 37 | qponly | _final2 | False | 0.564 | 1.609 | 0.029 | 0 | monitor: t = 58.6 s: COMMAND NOT SENT: robot B vy jumps 0.22 -> -0.29 in one step |
| 38 | ours | _final | False | 0.246 | 0.010 | -0.032 | 0 | contact -3.2 cm (a_right_shoulder_yaw_link) |
| 38 | qponly | _final2 | False | 4.403 | 6.912 | 0.026 | 0 | did not reach the goal (6.9 m short) |
| 39 | ours | _final | True | 0.240 | 0.006 | 0.005 | 0 | success |
| 39 | qponly | _final2 | False | 3.019 | 6.345 | 0.010 | 0 | monitor: t = 47.0 s: COMMAND NOT SENT: robot B vy jumps 0.25 -> -0.30 in one step |
| 40 | ours | _final | True | 0.165 | 0.002 | 0.005 | 0 | success |
| 40 | qponly | _final2 | False | 2.807 | 4.747 | 0.077 | 0 | did not reach the goal (4.7 m short) |

Logs (gzip): `logs/` = every run of both stages (`sim_rforest_sN_<tag>_*.csv.gz` with `_obstacles` / `_layout`); tags ours_p15dwz / ours_p20dwz (stage 1), ours_final / qponly_final (stage 2). Layouts: `layouts_s21-40.png`. Columns: deploy/robots/g1/nmpc/include/CoopLog.hpp plus the sim extras in each header.
