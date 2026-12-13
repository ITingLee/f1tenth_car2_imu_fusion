# Car 1 demo guide

**Monday: map the new track and make the waypoint file. Tuesday: load Monday's map, localize the car, and hand over to Everett for MPPI.**

Use **Car 1**, **ROS domain 51**, and branch **`feature/slam-race-ready`**. Use Monday's new map and waypoints together. The repository's `race_track/` folder is from the old venue.

## Before Monday: update the software once

**On the Jetson over SSH**, stop any old launches and check `git status --short` in `~/car2_ws`. If there are local edits, preserve them before updating. From the clean checkout:

```bash
cd ~/car2_ws
git fetch origin
git switch feature/slam-race-ready
git pull --ff-only origin feature/slam-race-ready
bash scripts/build_car.sh
```

**On the Ubuntu laptop (UTM), outside SSH**, use the same branch in `~/car2_replay_ws`. If you need a fresh copy:

```bash
git clone -b feature/slam-race-ready https://github.com/ITingLee/f1tenth_car2_imu_fusion.git ~/car2_replay_ws
```

## Monday: map the new track

**1. Start the hardware.** Open two SSH terminals to the same Jetson (`ssh orin@CAR_IP`, replacing `CAR_IP` with the actual address). Keep both terminals open. Reuse the running launch if either one is already up.

**Car terminal 1 · LiDAR**
```bash
bash ~/car2_ws/scripts/car.sh car1 sensors
```

**Car terminal 2 · joystick and motor interface**
```bash
bash ~/car2_ws/scripts/car.sh car1 teleop
```

**2. Start mapping.** Place the car flat at a recognizable starting point. Take a photo of its position and heading for Tuesday. Keep it still for gyro calibration. In **car terminal 3**:

```bash
bash ~/car2_ws/scripts/car.sh car1 mapping \
  start_controller:=false wheel_vx_sign:=-1.0
```

In another SSH terminal, check fusion. Wait for `data: true` before driving.

```bash
bash ~/car2_ws/scripts/car.sh car1 check
```

**3. Open RViz and drive a lap.** On the **laptop, outside SSH**, open the live mapping view:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
rviz2 -d ~/car2_replay_ws/src/f1tenth_control/rviz/slam_mapping.rviz
```

To use Disparity Extender, open a separate SSH terminal:

```bash
bash ~/car2_ws/scripts/car.sh car1 disparity
```

The expected joystick controls are **LB for manual** and **RB for autonomous**. Verify the controls and release-to-stop with the wheels off the ground. If you lift the car after starting mapping, put it back at the start and restart mapping before driving. Start with a short run. If Disparity struggles, release RB and stop it with `Ctrl+C`. Everett can try reactive MPPI, or you can finish the lap manually with LB. **Keep mapping running and use one autonomous controller at a time.** In RViz, check that the map covers the whole loop and the scan lines up with the walls.

**4. Save the map.** Stop the car and the driving controller. Leave **car terminal 3** running while you save. In another SSH terminal:

```bash
bash ~/car2_ws/scripts/car.sh car1 save-session
```

Copy the full directory printed after **`Session saved:`**. The session includes the map image and the two files needed to reload the SLAM pose graph. Once the save succeeds, stop mapping with `Ctrl+C` and let the recorder finish before moving the car.

**5. Generate the centerline and send it back.** Run these commands in the **same laptop terminal, outside SSH**. When prompted, paste the exact `Session saved:` directory, without `/track` at the end.

```bash
read -rp 'Jetson IP: ' car_ip
read -rp 'Saved session directory: ' session_dir
scp -r "orin@$car_ip:$session_dir" "$HOME/Downloads/"
result_dir="$HOME/Downloads/$(basename "$session_dir")"
```

Once the copy finishes, run this in the same terminal. `ccw` is counterclockwise. Use `cw` for clockwise.

```bash
python3 ~/car2_replay_ws/src/f1tenth_control/scripts/extract_centerline.py \
  "$result_dir/track.yaml" --output-dir "$result_dir" --direction ccw
xdg-open "$result_dir/centerline_preview.png"
cat "$result_dir/centerline_report.json"
```

Check for one closed loop on the track and `clearance_check_passed: true`. Show Everett any tight turns marked in the preview before testing. Then send the waypoint CSV back to the **same session directory** on the Jetson:

```bash
scp "$result_dir/centerline_waypoints.csv" "orin@$car_ip:$session_dir/"
printf 'Tuesday session directory: %s\n' "$session_dir"
```

**Before leaving:** save the printed directory and the start photo in the team notes. Keep the laptop copy of the session. If Everett runs MPPI on his own computer, give him the new CSV and confirm where he saved it.

## Tuesday: localize and hand over to Everett

**1. Restart LiDAR and teleop** using the two hardware commands from Monday. Put the car on the track facing the intended driving direction and keep it still. In **car terminal 3**, enter Monday's saved session directory:

```bash
read -rp 'Monday session directory: ' session_dir
bash ~/car2_ws/scripts/car.sh car1 localization \
  graph:="$session_dir/track" auto_initial_pose:=false \
  wheel_vx_sign:=-1.0 ekf_frequency:=50.0
```

If the car is exactly at the saved map origin **and** facing its original direction, you can choose automatic initialization by replacing `auto_initial_pose:=false` with `auto_initial_pose:=true initial_x:=0.0 initial_y:=0.0 initial_yaw:=0.0`.

**2. Set the initial pose and check it.** On the **laptop, outside SSH**:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
rviz2 -d ~/car2_replay_ws/src/f1tenth_control/rviz/slam_localization.rviz
```

For manual mode, wait for **`SLAM is ready. Set the initial position...`** in car terminal 3. In RViz, choose **2D Pose Estimate**. Click where the car is, drag toward the actual **front of the car**, then release. Check that the live scan matches the mapped walls. In another SSH terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/car2_ws/install/setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
ros2 topic echo /localization/ready --once
ros2 topic echo /localization/pose --once
```

Look for **`data: true`** and **`frame_id: map`**. If the scan is shifted from the walls, set the pose again while the controller is stopped.

**3. Tell Everett when localization is ready.** Give him Monday's `centerline_waypoints.csv` path and confirm **domain 51**, scan alignment, and that Disparity is stopped. Leave LiDAR, teleop, and localization running. Everett starts MPPI in waypoint mode. If he uses another computer, he needs the CSV on that computer and access to the same ROS topics.

Start with a short test. To end the run, release RB and have Everett stop MPPI first. Then stop localization and the hardware launches you started.

## If a step gets stuck

- **Fusion stays false:** keep the car still. Check the teleop logs and confirm that wheel odometry and IMU data are arriving. Wait for gyro calibration before trying again.
- **RViz shows no data:** check that the laptop and Jetson are on the same network and ROS domain 51. The laptop runs RViz locally.
- **Localization cannot load the map:** confirm the path points to Monday's session and that it contains both `track.posegraph` and `track.data`.
- **The centerline script reports a missing Python package:** on Ubuntu, install `python3-numpy python3-scipy python3-skimage python3-pil python3-yaml python3-matplotlib python3-networkx` with `sudo apt install`.

- ## Optional: tune Disparity Extender during Monday mapping

Start with the defaults. To change a setting, release **RB**, wait for the car to stop, and stop Disparity with **Ctrl+C** in its SSH terminal. Leave mapping running. Restart Disparity and add one `-p name:=value` option. For example, if the car consistently drives too close to a side wall, try increasing the clearance target from 0.45 m to 0.50 m:

```bash
bash ~/car2_ws/scripts/car.sh car1 disparity \
  -p side_target_clearance:=0.50
```

| Setting | Default | When to adjust |
|---|---:|---|
| `side_target_clearance` | 0.45 m | Increase slightly if wall correction starts too late. |
| `side_steering_gain` / `side_max_correction` | 0.65 rad/m / 0.08 rad | If the wall correction makes the car swing back and forth, try lowering one of these. The gain changes how strongly it responds and the cap limits the added steering. |
| `min_speed` / `max_speed` | 0.55 / 0.60 m/s | If the car approaches bends too fast, try lowering `max_speed` toward `min_speed`. Keep `min_speed <= max_speed` and confirm the car still moves reliably. |

After each change, test the same short stretch and one turn. If behavior gets worse, stop and restart with the plain command to restore defaults. Keep the front and side stop distances (0.55 m and 0.22 m) and the watchdogs enabled. If it repeatedly stops, read the warning and finish the lap with manual control if needed.

The disparity threshold (0.25 m) and the safety margin (0.18 m) are constants in the current Python code. The `-p` options above apply only to the Disparity node used for mapping.

