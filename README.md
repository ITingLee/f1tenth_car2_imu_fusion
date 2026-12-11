## 最終操作版

目前使用 `feature/slam-race-ready`。請先看 [FINAL_RUNBOOK.md](FINAL_RUNBOOK.md)：保存 2026-12-09 成功的 track、定位 EKF 50 Hz，以及自動 `(0,0,0)`／RViz 手動初始位置選項。基準檔案可用 `python3 scripts/verify_final_track.py` 核對。

# F1TENTH Car 1 / Car 2 IMU + wheel odometry mapping

Start here: [三個視窗測試步驟](CAR2_START_HERE.md).

- Explicit car1 / car2 profiles; car2 reverses only wheel vx entering EKF, never motor commands.
- `car.sh ... disparity` defaults to 0.55--0.60 m/s, keeping scan and fusion watchdogs.
- EKF 20 Hz; SLAM 5 cm, using the settings from the offline comparison.
- One mapping command starts fusion, EKF, SLAM, controller and raw/filtered rosbag recording.
- Centerline extraction preserves map obstacles, reports full-loop clearance and outputs headerless x_m,y_m,yaw_deg CSVs; the controller manages speed separately. Single-pixel noise removal requires an explicit option.
- Offline tools are in tools/replay; look-ahead bias is never used by live fusion.

For the current Car 1 procedure (controller fallback during mapping, then saved
SLAM localization and MPPI tracking after carrying the car), see [RACE_DAY.md](RACE_DAY.md)
on `feature/slam-race-ready`. Mapping and controllers can run in separate terminals.
MPPI remains Everett's responsibility; this branch supplies its localization interface.

Car 2 wheel direction was checked with the 2026-12-05 bag. Car 1 profile, live timing and increased controller speed still need stand and low-speed vehicle checks. Blank IMU frame override assumes planar body alignment; it is not a mounting calibration.

Original base workspace documentation follows.

---


# Base ROS2 workspace for F1Tenth Platform

see [wiki](https://github.com/UIUC-Robotics/f1tenth_ws/wiki) for usage and documentation
