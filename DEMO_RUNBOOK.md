# Car 1 demo guide

**Monday: map the new track and make the waypoint file. Tuesday: load Monday's map, localize the car, and hand over to Everett for MPPI.**

Use **Car 1**, **ROS domain 51**, and branch **`feature/slam-race-ready`**. Use Monday's new map and waypoints together. The checkout starts with the old venue's `race_track/`. Step 5 replaces the Jetson's working copy of that folder with Monday's package.

## Before Monday: update the software once

**On the Jetson over SSH**, stop any old launches and check `git status --short` in `~/car2_ws`. If there are local edits, preserve them before updating. From the clean checkout:

```bash
cd ~/car2_ws
git fetch origin
git switch feature/slam-race-ready
git pull --ff-only origin feature/slam-race-ready
bash scripts/build_car.sh
```

**On the Ubuntu laptop, outside SSH**, use the same branch in `~/car2_replay_ws`. If you need a fresh copy:

```bash
git clone -b feature/slam-race-ready https://github.com/ITingLee/f1tenth_car2_imu_fusion.git ~/car2_replay_ws
```

**Janine: install the centerline packages before Monday.** Run this in the Ubuntu terminal, outside SSH:

```bash
sudo apt update
sudo apt install -y python3-numpy python3-scipy python3-skimage python3-pil \
  python3-yaml python3-matplotlib python3-networkx
python3 ~/car2_replay_ws/src/f1tenth_control/scripts/extract_centerline.py --help
```

The last command should print the script's options. RViz needs ROS 2 Jazzy. If Jazzy is installed and `rviz2` is missing after sourcing it, install RViz there:

```bash
sudo apt install -y ros-jazzy-rviz2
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

**5. Generate and package the centerline.** Use the **same UTM terminal, outside SSH**, for all four blocks below. Enter only the Jetson IP. The first block finds the newest Car 1 session with a nonempty `session.json`.

```bash
read -rp 'Jetson IP: ' car_ip
latest_map=$(ssh "orin@$car_ip" 'find "$HOME/car2_ws/maps" -mindepth 2 -maxdepth 2 -type f -name session.json -path "*/car1_session_*/session.json" -size +0c -printf "%h\n" | sort | tail -n 1')
printf 'Session: %s\n' "$latest_map"
```

Compare the printed path with the `Session saved:` line from Step 4. If it is empty or from an older run, check SSH and the save result before continuing.

```bash
if [ -n "$latest_map" ]; then
  result_dir="$HOME/Downloads/car1_results/$(basename "$latest_map")"
  mkdir -p "$result_dir/map" &&
  scp "orin@$car_ip:$latest_map/track.yaml" \
      "orin@$car_ip:$latest_map/track.pgm" \
      "orin@$car_ip:$latest_map/track.posegraph" \
      "orin@$car_ip:$latest_map/track.data" \
      "orin@$car_ip:$latest_map/session.json" "$result_dir/map/"
else
  echo 'No saved session found. Check SSH and save-session before continuing.'
fi
```

After the copy succeeds, run the extractor. It lists waypoints **counterclockwise** around the loop by default. Add `--direction cw` to the Python command only if the car will drive the loop clockwise.

```bash
python3 ~/car2_replay_ws/src/f1tenth_control/scripts/extract_centerline.py \
  "$result_dir/map/track.yaml" --output-dir "$result_dir/centerline"
xdg-open "$result_dir/centerline/centerline_preview.png"
cat "$result_dir/centerline/centerline_report.json"
```

Check for one closed loop on the track and `clearance_check_passed: true`. Show Everett any tight turns marked in the preview. With the driving controller stopped, run this last block. It packs the matching map, pose graph and waypoints into `race_track/`, backs up the previous folder to the Jetson's home directory, then sends Monday's package to `~/car2_ws/race_track/`.

```bash
mkdir -p "$result_dir/race_track" &&
cp "$result_dir/map/track.yaml" "$result_dir/map/track.pgm" \
   "$result_dir/map/track.posegraph" "$result_dir/map/track.data" \
   "$result_dir/map/session.json" "$result_dir/race_track/" &&
cp "$result_dir/centerline/centerline_waypoints.csv" \
   "$result_dir/centerline/centerline_preview.png" \
   "$result_dir/centerline/centerline_report.json" "$result_dir/race_track/" &&
ssh "orin@$car_ip" 'if [ -d "$HOME/car2_ws/race_track" ]; then
  cp -a "$HOME/car2_ws/race_track" "$HOME/race_track_backup_$(date +%Y%m%d_%H%M%S)"
fi' &&
scp -r "$result_dir/race_track" "orin@$car_ip:~/car2_ws/"
```

**Before leaving:** confirm the upload succeeded and keep the laptop's `race_track/` copy and start photo. If Everett runs MPPI on a separate computer, give him the CSV from this package. On the Jetson, this replaces the working copy of the tracked `race_track/` files, so Git may list local changes afterward. Leave the saved demo files in place for Tuesday.



## Tuesday: localize and hand over to Everett

**1. Restart LiDAR and teleop** using the two hardware commands from Monday. Put the car on the track facing the intended driving direction and keep it still. In **car terminal 3**, load the package from the fixed path:

```bash
bash ~/car2_ws/scripts/car.sh car1 localization \
  graph:="$HOME/car2_ws/race_track/track" auto_initial_pose:=false \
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

**3. Tell Everett when localization is ready.** On the Jetson, the CSV path is `~/car2_ws/race_track/centerline_waypoints.csv`. Confirm **domain 51**, scan alignment, and that Disparity is stopped. Leave LiDAR, teleop, and localization running. Everett starts MPPI in waypoint mode. If he uses another computer, he needs the CSV on that computer and access to the same ROS topics.

Start with a short test. To end the run, release RB and have Everett stop MPPI first. Then stop localization and the hardware launches you started.

## Optional: tune Disparity Extender during Monday mapping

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

## Troubleshooting appendix

**If the car moves unexpectedly:** release RB (or LB if driving manually), center the joystick, and stop the driving controller with `Ctrl+C`. If Everett started MPPI, ask him to stop it. Keep the car still while diagnosing. For a Disparity-only problem on Monday, leave mapping running so you can finish the same map. Save or screenshot the first error and the command that produced it.

Use a **spare SSH terminal on the Jetson** for the ROS checks below. Set up the terminal once:

```bash
source /opt/ros/jazzy/setup.bash
source ~/car2_ws/install/setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
```

### Setup, hardware and mapping

| What you see | What to do |
|---|---|
| Git refuses to switch or pull because of local edits | Run `git status --short` in the repo. Keep the edits and check with the teammate who made them before updating. |
| Build says `Missing dependencies`, or a launch says `Package ... not found` | Check that you're on the Jetson, on `feature/slam-race-ready`, with ROS Jazzy and the lab's `~/f1tenth_ws/install/setup.bash` available. Follow the missing-package instructions from `scripts/build_car.sh`, then rebuild. If only RViz is missing on the Ubuntu laptop, install `ros-jazzy-rviz2` there. |
| `Cannot find /vesc_to_odom_node` | Check the teleop terminal for the first error. Start teleop on the same Jetson before retrying mapping or localization. On Car 1, use domain 51. |
| `publish_tf must be False` | Check which workspace and teleop configuration are active. Use the branch's teleop configuration where VESC `publish_tf` is false. Then restart teleop and retry. EKF publishes `odom → base_link`. |
| `Stop the previous mapping/fusion/localization launch` | Stop the old launch with `Ctrl+C` in its original terminal and wait for it to exit. Leave sensors and teleop running. Start one mapping or localization launch. |
| `/fusion/ready` stays false, or fusion reports that it lost data | Hold the car still for gyro calibration. Check `/odom` and `/sensors/imu/raw` with the commands below. Check the fusion log if the streams are present but calibration never completes. If the log says fusion lost data after becoming ready, restore the streams, then restart mapping or localization with the car stationary. |
| RViz is blank, or Disparity says `LiDAR scan timed out` | Check the sensor launch and `/scan` on the Jetson. If the Jetson sees data and the laptop does not, check the network, ROS domain 51 and discovery settings in both terminals. Use the matching RViz config for mapping or localization. |
| `Message Filter ... queue is full` repeats, or SLAM keeps waiting for `odom → laser` | Give startup a moment. If it persists, check fusion, live scans, and `odom → laser` with the commands below. If the transform is missing, inspect the EKF and sensor launch logs. If the transform exists but the error persists, look for stale timestamps and check the clocks of the machines exchanging ROS data. |

Run the relevant check **one line at a time**. Press `Ctrl+C` when you have seen several updates or if a command keeps waiting.

```bash
ros2 node list
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic hz /sensors/imu/raw
ros2 run tf2_ros tf2_echo odom laser
```

### Disparity, saving and centerline

| What you see | What to do |
|---|---|
| `Another controller is already running` | Stop the old Disparity or ask Everett to stop MPPI, then start the intended controller. Use `ros2 topic info /drive -v` to check the publishers. |
| `Invalid side-clearance parameters` or `Invalid speed, steering or front-stop parameters` | Restart Disparity with the plain command to restore defaults. If you retry an override, change just one value. The side target must be greater than the side stop distance, and `min_speed` must be at most `max_speed`. |
| `No reachable beam has enough clearance`, `Side wall too close`, or `Front clearance below stop threshold` | Release RB. Check where the car stopped and look at the live scan. If it repeats, stop Disparity and finish the mapping lap manually with LB. Keep mapping running. |
| `save-session` reports a missing service, timeout or serialization error | Keep the car still and mapping open. Check the mapping terminal and confirm the completed map is visible in RViz. Retry once the map and services are responsive. Use the session only after you see `Session saved:` and verify the graph and map files are there. |
| `Mapping was already paused` or `Unexpected pause state after save` | Keep the car stopped. Check the SLAM terminal and confirm mapping has resumed before attempting another lap or save. If you cannot recover the existing map, restart mapping and save a new session after remapping. |
| `scp` fails, or the script cannot open `track.yaml` or `track.pgm` | Check the IP, login, and exact printed session directory. Recopy the complete session to the laptop and confirm both map files are together before extracting. |
| `ModuleNotFoundError` when extracting the centerline | Run Janine's package installation block at the top of this guide in the laptop terminal, then rerun extraction. |

If extraction reports **`No closed corridor loop exists`**, draws the wrong loop, or reports **`clearance_check_passed` as false**, compare the saved map with the physical course. If a barrier or a missing map section breaks the loop, remap and generate a fresh centerline. Review the new preview before handing it to Everett.

### Tuesday localization and MPPI handoff

| What you see | What to do |
|---|---|
| `Missing or empty serialized SLAM file` | Check that `graph:=` points to `~/car2_ws/race_track/track` on the Jetson. Confirm both `track.posegraph` and `track.data` are present and nonempty, then retry with Monday's full package if needed. |
| `LOCALIZATION BLOCKED` or `Waiting for an initial map pose` | Read the rest of the line first. If fusion, EKF or LiDAR is missing, fix that stream. In manual mode, wait for the prompt from the localization terminal, then use **2D Pose Estimate** in RViz. Enter the actual position and drag toward the front of the car. |
| Ready is false, the scan is offset, or the car was picked up | Keep MPPI stopped. If the initial guess is wrong, give a better pose. If the car was lifted or carried, place it flat, restart localization, and initialize again. Check scan alignment and `/localization/ready` before restarting MPPI. |
| Everett starts MPPI but the car stays still | Confirm Everett can receive `/localization/pose` and `/localization/ready` on domain 51. Verify his CSV is from Monday's session and exists on the machine running MPPI. With the car secured, check LB/RB and the controller publisher using `ros2 topic info /drive -v`. If a controller traceback appears, give Everett the first error. |

For a localization problem, these are the useful checks on the Jetson or on Everett's computer with the same ROS settings. Run them one at a time:

```bash
ros2 topic echo /localization/ready --once
ros2 topic echo /localization/pose --once
ros2 run tf2_ros tf2_echo map base_link
```

If you need help, share the **terminal number, command, and first error**, plus a screenshot of the RViz scan and map when the issue involves alignment.


