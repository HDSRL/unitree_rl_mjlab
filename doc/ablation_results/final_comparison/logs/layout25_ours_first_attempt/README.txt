Layout 25, ours, first attempt (2026-12-23 00:12, record_final_comparison.sh): the simulator did not load the scene
at start (coordinator: 'The simulator scene has no payload box'), and a knee joint (motor 3) read 0.000 rad -> Passive before
anything moved, so the coordinator never opened its log (it opens it at the grasp zeroing). What exists:
  velocity_2026-12-23_00-12-53_{a,b}.csv.gz: the two robot controllers' logs of that attempt (created at the trip)
  batch log excerpt:
    === RF_s25_ours_final (00:12)
    [2026-12-23 00:12:53.510] [critical] SAFETY: motor 3 position 0.000 outside [0.061, 2.731] -> Passive
    === RF_s25_qponly_final (00:13)
The program output folder of that attempt (/tmp/coop_nmpc_RF_s25_ours_final) was overwritten by the rerun at 01:18.
