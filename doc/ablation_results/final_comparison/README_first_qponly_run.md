# Final comparison on random forests (closed loop)
Setup: MuJoCo, two G1s on the v2.5 policy, taped 1.5 kg box, the coordinator with all safety monitors. 20 random layouts of the forest's 14 pillars (same path, goal, timing). The CBFs of both methods see every pillar 8 cm wider (arms are not in the CBF model); the sim keeps the true pillars. Both methods: palm-orientation limit theta_max and the turn-rate limit |dwz| <= 0.5 rad/s per step (the command monitor allows 0.6). Success = final error < 15 cm, no safety stop or hold, the run not cut short, no real contact (true robot and box geometry vs the true pillars, MuJoCo collision detection on the saved states).
Stage 1, theta_max = 15 deg (layouts 1-20): **13/20** successes, mean RMS of the successes 23.3 cm
Stage 1, theta_max = 20 deg (layouts 1-20): **11/20** successes, mean RMS of the successes 19.5 cm

**Chosen: theta_max = 15 deg.**

## Stage 1 (ours only, layouts 1-20)
| setting | layout | success | RMS m | final err m | true clearance m | result |
|---|---|---|---|---|---|---|
| _p15dwz | 1 | False | 0.209 | 0.017 | -0.014 | contact -1.4 cm (a_right_shoulder_yaw_link) |
| _p15dwz | 2 | True | 0.132 | 0.007 | 0.042 | success |
| _p15dwz | 3 | True | 0.122 | 0.009 | 0.027 | success |
| _p15dwz | 4 | True | 0.421 | 0.010 | 0.012 | success |
| _p15dwz | 5 | True | 0.389 | 0.011 | 0.048 | success |
| _p15dwz | 6 | False | 0.278 | 0.015 | -0.029 | contact -2.9 cm (a_right_elbow_link) |
| _p15dwz | 7 | True | 0.124 | 0.007 | 0.035 | success |
| _p15dwz | 8 | True | 0.135 | 0.012 | 0.056 | success |
| _p15dwz | 9 | True | 0.233 | 0.011 | 0.042 | success |
| _p15dwz | 10 | False | 0.421 | 0.008 | -0.057 | contact -5.7 cm (a_right_elbow_link) |
| _p15dwz | 11 | True | 0.414 | 0.010 | 0.024 | success |
| _p15dwz | 12 | False | 0.213 | 0.936 | 0.027 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p15dwz | 13 | False | 0.545 | 0.012 | 0.036 | monitor: t = 50.4 s: COMMAND NOT SENT: robot B vy jumps -0.29 -> 0.30 in one step (held, then continued) |
| _p15dwz | 14 | False | 0.176 | 0.011 | -0.002 | contact -0.2 cm (b_right_shoulder_yaw_link) |
| _p15dwz | 15 | True | 0.145 | 0.009 | 0.003 | success |
| _p15dwz | 16 | True | 0.130 | 0.016 | 0.020 | success |
| _p15dwz | 17 | False | 0.254 | 0.739 | 0.010 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p15dwz | 18 | True | 0.313 | 0.006 | 0.011 | success |
| _p15dwz | 19 | True | 0.251 | 0.009 | 0.056 | success |
| _p15dwz | 20 | True | 0.216 | 0.013 | 0.002 | success |
| _p20dwz | 1 | False | 0.203 | 0.013 | -0.018 | contact -1.8 cm (a_right_shoulder_yaw_link) |
| _p20dwz | 2 | True | 0.129 | 0.011 | 0.047 | success |
| _p20dwz | 3 | True | 0.116 | 0.009 | 0.028 | success |
| _p20dwz | 4 | False | 0.399 | 1.232 | 0.015 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p20dwz | 5 | False | 0.297 | 0.006 | -0.033 | contact -3.3 cm (a_right_shoulder_yaw_link) |
| _p20dwz | 6 | False | 0.256 | 0.012 | -0.025 | contact -2.5 cm (a_right_shoulder_yaw_link) |
| _p20dwz | 7 | True | 0.141 | 0.009 | 0.045 | success |
| _p20dwz | 8 | True | 0.135 | 0.003 | 0.059 | success |
| _p20dwz | 9 | True | 0.232 | 0.012 | 0.041 | success |
| _p20dwz | 10 | False | 0.406 | 0.005 | -0.044 | contact -4.4 cm (a_right_shoulder_yaw_link) |
| _p20dwz | 11 | False | 0.319 | 0.637 | 0.025 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p20dwz | 12 | True | 0.419 | 0.003 | 0.034 | success |
| _p20dwz | 13 | False | 0.216 | 0.550 | -0.128 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p20dwz | 14 | True | 0.197 | 0.008 | 0.018 | success |
| _p20dwz | 15 | True | 0.143 | 0.013 | 0.023 | success |
| _p20dwz | 16 | True | 0.131 | 0.007 | 0.017 | success |
| _p20dwz | 17 | True | 0.272 | 0.020 | 0.021 | success |
| _p20dwz | 18 | False | 0.201 | 0.509 | -0.193 | joint-limit trip -> Passive (robot B: motor 26 position 1.775 outside [-1.775, 1.775]) |
| _p20dwz | 19 | True | 0.225 | 0.013 | 0.038 | success |
| _p20dwz | 20 | False | 0.215 | 0.012 | -0.023 | contact -2.3 cm (a_right_elbow_link) |

## Stage 2 (the reported result: new layouts 21-40, both methods, same limits)
- Successes: **ours 15/20**, CBF-QP only 1/20
- Payload RMS lower for ours in **20/20** layouts
- Where both succeed (1): ours 13.0 +- 0.0 cm, CBF-QP only 56.5 +- 0.0 cm
- Wilcoxon signed-rank on the RMS of all 20 layouts (ours < CBF-QP only): p = 9.5e-07
- Reruns (simulation infrastructure, not the controller; the newest run of each is used, the first one is kept in the logs): ours layout 25 (the simulator did not load the scene at start: no payload box, a knee joint read 0 -> Passive before anything moved) and ours layout 32 (simulated mocap lost robot A for 0.3 s, the measurement monitor stopped the run).

Failure reasons:

- ours: layout 25: did not reach the goal (1.2 m short); layout 27: contact -2.0 cm (a_right_elbow_link); layout 28: joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]); layout 35: contact -4.2 cm (a_right_shoulder_yaw_link); layout 38: contact -3.2 cm (a_right_shoulder_yaw_link)
- CBF-QP only: layout 21: did not reach the goal (7.4 m short); layout 22: did not reach the goal (9.2 m short); layout 23: did not reach the goal (2.1 m short); layout 24: did not reach the goal (5.0 m short); layout 25: did not reach the goal (2.0 m short); layout 26: did not reach the goal (8.0 m short); layout 27: did not reach the goal (9.2 m short); layout 28: did not reach the goal (3.7 m short); layout 29: did not reach the goal (9.0 m short); layout 30: did not reach the goal (8.6 m short); layout 32: did not reach the goal (4.5 m short); layout 33: did not reach the goal (5.4 m short); layout 34: did not reach the goal (4.0 m short); layout 35: did not reach the goal (7.1 m short); layout 36: joint-limit trip -> Passive (robot B: motor 26 position 1.775 outside [-1.775, 1.775]); layout 37: did not reach the goal (2.1 m short); layout 38: did not reach the goal (6.9 m short); layout 39: did not reach the goal (8.8 m short); layout 40: did not reach the goal (4.7 m short)

| layout | method | success | RMS m | final err m | true clearance m | result |
|---|---|---|---|---|---|---|
| 21 | ours | True | 0.428 | 0.010 | 0.023 | success |
| 21 | qponly | False | 4.785 | 7.390 | 0.081 | did not reach the goal (7.4 m short) |
| 22 | ours | True | 0.251 | 0.010 | 0.002 | success |
| 22 | qponly | False | 6.091 | 9.169 | 0.020 | did not reach the goal (9.2 m short) |
| 23 | ours | True | 0.209 | 0.007 | 0.030 | success |
| 23 | qponly | False | 1.346 | 2.097 | 0.017 | did not reach the goal (2.1 m short) |
| 24 | ours | True | 0.242 | 0.009 | 0.033 | success |
| 24 | qponly | False | 2.995 | 4.970 | 0.035 | did not reach the goal (5.0 m short) |
| 25 | ours | False | 0.669 | 1.212 | 0.001 | did not reach the goal (1.2 m short) |
| 25 | qponly | False | 1.281 | 2.010 | 0.058 | did not reach the goal (2.0 m short) |
| 26 | ours | True | 0.257 | 0.013 | 0.007 | success |
| 26 | qponly | False | 5.221 | 7.966 | 0.016 | did not reach the goal (8.0 m short) |
| 27 | ours | False | 0.345 | 0.009 | -0.020 | contact -2.0 cm (a_right_elbow_link) |
| 27 | qponly | False | 6.110 | 9.232 | 0.100 | did not reach the goal (9.2 m short) |
| 28 | ours | False | 0.173 | 0.473 | -0.102 | joint-limit trip -> Passive (robot A: motor 26 position 1.775 outside [-1.775, 1.775]) |
| 28 | qponly | False | 2.168 | 3.727 | 0.043 | did not reach the goal (3.7 m short) |
| 29 | ours | True | 0.335 | 0.021 | 0.009 | success |
| 29 | qponly | False | 6.077 | 9.045 | 0.022 | did not reach the goal (9.0 m short) |
| 30 | ours | True | 0.585 | 0.008 | 0.008 | success |
| 30 | qponly | False | 5.742 | 8.576 | 0.016 | did not reach the goal (8.6 m short) |
| 31 | ours | True | 0.130 | 0.011 | 0.022 | success |
| 31 | qponly | True | 0.565 | 0.069 | 0.041 | success |
| 32 | ours | True | 0.177 | 0.013 | 0.021 | success |
| 32 | qponly | False | 3.552 | 4.532 | 0.022 | did not reach the goal (4.5 m short) |
| 33 | ours | True | 0.227 | 0.014 | 0.005 | success |
| 33 | qponly | False | 3.331 | 5.441 | 0.041 | did not reach the goal (5.4 m short) |
| 34 | ours | True | 0.341 | 0.012 | 0.027 | success |
| 34 | qponly | False | 2.459 | 4.037 | 0.056 | did not reach the goal (4.0 m short) |
| 35 | ours | False | 0.289 | 0.009 | -0.042 | contact -4.2 cm (a_right_shoulder_yaw_link) |
| 35 | qponly | False | 4.492 | 7.114 | 0.063 | did not reach the goal (7.1 m short) |
| 36 | ours | True | 0.180 | 0.004 | 0.036 | success |
| 36 | qponly | False | 0.679 | 1.773 | 0.056 | joint-limit trip -> Passive (robot B: motor 26 position 1.775 outside [-1.775, 1.775]) |
| 37 | ours | True | 0.173 | 0.015 | 0.035 | success |
| 37 | qponly | False | 1.174 | 2.142 | 0.031 | did not reach the goal (2.1 m short) |
| 38 | ours | False | 0.246 | 0.010 | -0.032 | contact -3.2 cm (a_right_shoulder_yaw_link) |
| 38 | qponly | False | 4.411 | 6.916 | 0.023 | did not reach the goal (6.9 m short) |
| 39 | ours | True | 0.240 | 0.006 | 0.005 | success |
| 39 | qponly | False | 5.827 | 8.787 | 0.020 | did not reach the goal (8.8 m short) |
| 40 | ours | True | 0.165 | 0.002 | 0.005 | success |
| 40 | qponly | False | 2.808 | 4.750 | 0.097 | did not reach the goal (4.7 m short) |

Logs (gzip): `logs/` = every run of both stages (`sim_rforest_sN_<tag>_*.csv.gz` with `_obstacles` / `_layout`); tags ours_p15dwz / ours_p20dwz (stage 1), ours_final / qponly_final (stage 2). Layouts: `layouts_s21-40.png`. Columns: deploy/robots/g1/nmpc/include/CoopLog.hpp plus the sim extras in each header.
