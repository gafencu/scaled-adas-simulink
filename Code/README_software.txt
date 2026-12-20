ADAS_Final - final software of the 1/10-scale ADAS vehicle (state of 11 Dec 2026)

MATLAB_Simulink/
  ADAS_Model_Final.slx        Simulink model (MATLAB R2025b, fixed step 1/15 s, real-time pacing).
                              Subscribes /scan (LaserScan, max array size set to 1080), /cones, /stop_sign; publishes /cmd_drive.
                              StartFcn/StopFcn start/stop the perception worker (PerceptionControl).
  block_code/                 code of the Controller, Planning and PackDrive MATLAB Function blocks as .m (read-only copies)
  Perception_Worker.m         camera (YOLOX cones + COCO stop sign) + LiDAR clusters + IMU yaw tracker -> /cones, /stop_sign (10 Hz)
  PerceptionControl.m         launches Perception_Worker on a parallel worker
  Vehicle_Params.m            geometry (wheelbase 0.275 m, LiDAR 0.070 m ahead of the front axle, ...)
  coneDetector.mat, ground_homography.mat   trained YOLOX cone detector, camera-to-ground homography
  View_Cones.m                live viewer (camera, LiDAR, cones, drive command) - run in a second MATLAB
  Test_IMU.m, Test_ESC.m, Check_Sensors.m   bench tests
  Measure_Transport_Latency.m, Measure_Cone_Calibration.m, Calibrate_Ground_Homography.m,
  Perception_Eval.m, Eval_Clean_mAP.m       measurement/evaluation scripts used for the revision
RaspberryPi/   pi_drive_forwarder.py (/cmd_drive -> Arduino serial, 0.5 s watchdog), IMU notes
               (start_sensors.sh and the systemd service live on the Pi: ~/start_sensors.sh, rc_car_sensors.service)
Arduino/       firmware (manual/autonomous switch, 500 ms serial failsafe, steering clamp)
Laptop_bridge/ ZenohBridge RUN THIS.bat (ROS_DISTRO=jazzy, listens on tcp/0.0.0.0:7447)

Start-up (laptop): bridge bat; in every MATLAB first:
    setenv('FASTDDS_BUILTIN_TRANSPORTS','UDPv4'); pctconfig('hostname','localhost');
then parpool('Processes',1); open ADAS_Model_Final.slx with EnableMotion = 0, Run, then EnableMotion = 1.

Final parameters (Controller block):
  CRUISE 1560 us, THR_MAX 1590 us - NOTE: CRUISE/THR_MAX are tuned by hand to the NiMH battery state (no wheel-speed sensor yet);
  recorded series: TSR/AEB/ACC on 10 Dec CRUISE 1560 / THR_MAX 1564; lane-keeping runs used
  CRUISE 1590 / THR_MAX 1593), stall step 3 us, bleed 1 us/step, CURVE_K 0.05,
  KP 0.7, TAU 0.08 s, rate limit 150 deg/s, steering 1100-1900 us (+-28.8 deg), LiDAR offset 0 deg, front FOV 160 deg,
  AEB 0.25 m / ACC 0.60 m inside a +-0.13 m corridor, TSR hold 45 steps (3 s), cool-down 180 steps (12 s).
Planning: pure pursuit Ld 0.50 m (rear axle). Perception_Worker: cone thr 0.40, stop-sign thr 0.10 + area >= 0.6 %,
  LiDAR clusters <= 0.03 m wide within 1.8 m, tracker gate 0.35 m, EMA alpha 0.7, timeout 0.8 s.
History of all changes: Reviewer_Revision_Package_2026-12-10/03_Code/PARAMETERS.txt

Safety note (11 Dec): the Controller stops the vehicle if no new LiDAR scan arrives for 8 cycles (0.53 s). After a LiDAR USB
replug the sllidar driver does not recover (port re-enumerated): reboot the Raspberry Pi.
