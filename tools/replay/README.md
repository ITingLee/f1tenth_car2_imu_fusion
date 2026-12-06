# Offline Car 2 wheel direction comparison

Only for the verified car2_debug_20261205_183014 bag and ROS 2 Jazzy replay workspace.
Never install this adapter on the car. Domain 152 and localhost discovery are forced.

Stop the old replay first (Ctrl+C), extract this folder to ~/Downloads, then run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/car2_replay_ws/install/setup.bash
python3 ~/car2_replay_ws/tools/replay/run_replay.py ~/Downloads/car2_debug_20261205_183014 --flip-wheel-vx --rviz
```

This reverses ONLY wheel twist linear.x entering fusion and transforms its covariance consistently. Raw bag, IMU, laser, motor commands, SLAM settings and watchdogs are unchanged. Wheel pose/yaw are not fused. The stationary-tail gyro bias and unverified planar IMU mounting approximation remain limitations of the original replay.

For the original-sign comparison, stop all nodes with Ctrl+C and run the same command without --flip-wheel-vx. Each run starts a fresh EKF/map. Do not run both together or pause/seek/loop playback.

Playback should take about 56 seconds including startup. PLAYBACK FINISHED marks the end, while nodes remain alive for map viewing. End-of-bag timeout/stopping warnings are expected. In RViz set Fixed Frame=map, Map Topic=/map, Durability=Transient Local.

A better map supports the wheel-sign hypothesis but does not prove mounting, gyro scale or localization accuracy. If still distorted, retain results for further diagnosis; do not tune motor calibration from this alone.

Validated locally: Python syntax and isolated adapter transform behavior. Full ROS replay must be checked in UTM.
