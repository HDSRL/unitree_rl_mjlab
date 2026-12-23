# Mass ablation (MuJoCo, closed loop)

Two G1s (v2.5 policy) carry the taped box; the NMPC is kinematic and does not know the mass. Only the sim box mass changes. Tape tears above 30 N for 10 ms. `palm cmd-vs-reached` = how far each palm is from where the NMPC sends it (the policy sagging under load).

| path | box kg | NMPC steps | solved | ran to s | solve median ms | box tracking RMS m | max m | final err m | mean height err m | max box tilt deg | palm cmd-vs-reached RMS m | max m | max tape N | tape torn | lowest pelvis m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| advisor | 1.5 | 299 | 299 | 30 | 63.2 | 0.277 | 0.598 | 0.011 | 0.00249 | 4.27 | 0.0119 | 0.025 | 15.6 | 0 | 0.774 |
| advisor | 3 | 299 | 299 | 29.9 | 63.5 | 0.304 | 0.648 | 0.0116 | 0.00213 | 4.04 | 0.0153 | 0.0277 | 17.1 | 0 | 0.775 |
| advisor | 5 | 299 | 299 | 30 | 64 | 0.325 | 0.693 | 0.0149 | 0.000451 | 4.44 | 0.0221 | 0.0347 | 19.5 | 0 | 0.773 |
| advisor | 7.5 | 221 | 220 | 22.1 | 63.4 | 0.487 | 0.91 | 0.57 | -0.0028 | 8.39 | 0.0344 | 0.047 | 27.6 | 1 | 0.769 |
| advisor | 10 | 30 | 30 | 3 | 62.5 | 0.0145 | 0.0291 | 0.0291 | 0.00255 | 2.78 | 0.0394 | 0.0435 | 30.3 | 1 | 0.776 |
| eight | 2 | 1300 | 1300 | 130 | 63.7 | 0.0106 | 0.0321 | 0.0155 | -0.00145 | 0.92 | 0.00938 | 0.0139 | 9.05 | 0 | 0.778 |
| eight | 4 | 1299 | 1299 | 130 | 63.9 | 0.0119 | 0.0439 | 0.00561 | -0.00278 | 1.35 | 0.0162 | 0.0226 | 14 | 0 | 0.777 |
| eight | 6 | 1299 | 1299 | 130 | 63.6 | 0.0152 | 0.0421 | 0.0166 | -0.0052 | 1.74 | 0.0239 | 0.029 | 19.8 | 0 | 0.776 |
| eight | 8 | 1299 | 1299 | 130 | 63.7 | 0.0168 | 0.0483 | 0.00484 | -0.0079 | 2.33 | 0.0332 | 0.0371 | 25.8 | 0 | 0.775 |

Logs:

- advisor 1.5 kg: `sim_mass_advisor_1p5kg_2026-12-20_17-58-35.csv`
- advisor 3 kg: `sim_mass_advisor_3kg_2026-12-20_18-02-04.csv`
- advisor 5 kg: `sim_mass_advisor_5kg_2026-12-20_17-59-45.csv`
- advisor 7.5 kg: `sim_mass_advisor_7p5kg_2026-12-20_18-03-18.csv`
- advisor 10 kg: `sim_mass_advisor_10kg_2026-12-20_18-00-56.csv`
- eight 2 kg: `sim_mass_eight_2kg_2026-12-20_18-04-35.csv`
- eight 4 kg: `sim_mass_eight_4kg_2026-12-20_18-07-29.csv`
- eight 6 kg: `sim_mass_eight_6kg_2026-12-20_18-10-26.csv`
- eight 8 kg: `sim_mass_eight_8kg_2026-12-20_18-13-19.csv`
