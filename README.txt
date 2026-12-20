Supplementary material - MATLAB/Simulink-based ADAS on a 1/10-scale vehicle (second revision, December 2026)
Code/      Final software (see Code/README_software.txt): Simulink model ADAS_Model_Final.slx (MATLAB R2025b) with
           Controller/Planning/PackDrive block code (block_code/), perception worker (camera-LiDAR-IMU tracker),
           evaluation scripts (Perception_Eval.m, Eval_Clean_mAP.m, Measure_Transport_Latency.m, Measure_Cone_Calibration.m),
           Raspberry Pi drive forwarder (0.5 s watchdog), Arduino firmware, Zenoh bridge launcher,
           PARAMETERS.txt (all parameters of the recorded runs and every change with its time),
           Analysis/cmd_intervals.py (intervals between /cmd_drive messages from the ros2 bags)
Data/      latency/ transport latency per message (.mat/.csv; 2.4 GHz 8 vs 30 FPS, 5 GHz 8 FPS)
           calibration/ ground-homography check on 20 independent points (cone_calibration_clean.csv, RMSE 1.2 cm);
                        cone_calibration.csv holds all 28 recordings, including repeated recordings of layouts 1 and 4
                        (the first recording of layout 4 was repeated because the cone at (0.2, -0.2) m had been
                        placed about 10 cm from its marked position); the clean file keeps the last recording of each position
           lane_keeping/ per-run metrics of the 14 lane-keeping runs (lka_summary.csv, columns below; configuration A,
                        LaserScan in the controller truncated to 128 ranges)
           longitudinal_results_2026-12-10.csv  TSR/AEB and ACC runs (configuration B, full scan); stop_cause gives the
                        cause of each stop (AEB on the obstacle, ACC ramp, or AEB on a boundary cone)
           timing/cmd_intervals_per_run.csv  /cmd_drive intervals per run, measured at the Raspberry Pi (bag receive time)
           detector_eval/ AP on all 463 test images and on the 411 images without a near-duplicate training frame
           perception_eval/ camera-only vs camera+LiDAR vs camera+LiDAR+IMU (static and rotation runs, processing times);
                        perception_eval_RESULTS.csv lists each run and its metrics
           failsafe/ link-loss, EnableMotion, Arduino, LiDAR- and camera-dropout tests (summary)
Videos/    S1 lane keeping, completed run (run 09); S2 lane keeping with cone contact (run 07);
           S3 stop sign then emergency stop before the obstacle (tsraeb_run2); S4 ACC with an obstacle pulled on a rope (acc_run01)
           (720p re-encodes of the original phone videos)
The raw ros2 bags (~1 GB) and the full-resolution videos of all runs are available from the authors on request.

lka_summary.csv columns: ok = completed without cone contact; T_s = time with throttle above neutral [s];
  e_mean/e_rmse/e_p95_cm = lateral offset of the vehicle from the centre of the next cone gate 0.15-0.8 m ahead [cm];
  pp/onecol/nocone_pct = share of cone-list updates with both colours / one colour / no cones; steer_abs = mean |steering| [deg];
  steer_sat_pct = share of time at the steering limit; thr = mean throttle command [us]
