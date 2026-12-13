# Car 1 demo runbook

**Monday: map the new venue and prepare its centerline. Tuesday: load Monday’s map, initialize localization, then hand over to Everett for MPPI.** Use the `feature/slam-race-ready` branch for both days. The repository’s `race_track/` folder is the previous test track. Use the new Monday session for this venue.

This guide assumes the assigned vehicle is **Car 1**, the Jetson checkout is `~/car2_ws`, and the visualizer and centerline script run in Ubuntu (for example, in UTM). Car 1 uses ROS domain **51** and the tested wheel velocity sign **`-1.0`**. If the car assignment changes, confirm the hardware settings for that car before proceeding.

## 1. Prepare the computers and terminals

One teammate should operate the joystick and watch the car. Another can run the terminals and watch RViz. Everett owns MPPI setup, start and stop. The mapping operator hands him the waypoint file, ROS domain and confirmed localization status.

Use the lab’s actual Jetson IP, login and network. From an **Ubuntu laptop terminal**, set the IP and connect:

```bash
read -rp 'Car 1 Jetson IP address: ' CAR_IP
ssh "orin@$CAR_IP"
```

`orin` is the login used in the previous test. Use the assigned login if it differs. An SSH terminal runs commands **on the car**. A laptop terminal that has not entered SSH runs commands **on the laptop**.

| Terminal | Where it runs | What it does |
|---|---|---|
| **Car A** | SSH to the Jetson | LiDAR |
| **Car B** | SSH to the same Jetson | Joystick, VESC and command mux |
| **Car C** | SSH to the same Jetson | Monday mapping or Tuesday localization |
| **Car D** | SSH to the same Jetson | Monday Disparity Extender, if used |
| **Car E** | SSH to the same Jetson | Checks and save commands |
| **Laptop RViz** | Ubuntu laptop, outside SSH | Shows live LiDAR, map and pose |
| **Laptop Files** | Ubuntu laptop, outside SSH | Copies files and generates the centerline |
| **Everett** | His existing controller environment | MPPI |

Each long-running command gets its own terminal. A command that keeps printing logs generally stays open. `Ctrl+C` stops the foreground command in that terminal.

On **Car E**, stop any old team launches before updating. Check for local edits first:

```bash
cd ~/car2_ws
git status --short
```

If there are local changes, check with whoever made them before switching branches. In a clean checkout:

```bash
git fetch origin
git switch feature/slam-race-ready
git pull --ff-only origin feature/slam-race-ready
bash scripts/build_car.sh
```

The build script expects ROS 2 Jazzy and the lab’s `~/f1tenth_ws/install/setup.bash` underlay, which supplies hardware dependencies. If it reports a missing package, use the package list it prints and the lab’s normal setup process. Wait for the build to finish successfully before opening the hardware terminals.

On **Laptop Files**, use a checkout of the same branch. If you do not already have a checkout at `~/car2_replay_ws`, create it:

```bash
git clone --branch feature/slam-race-ready --single-branch \
  https://github.com/ITingLee/f1tenth_car2_imu_fusion.git "$HOME/car2_replay_ws"
```

If it already exists, check for edits, then switch and pull the same branch as on the car. This laptop checkout supplies the RViz configurations and the Python centerline script. For a laptop missing the Python dependencies, the Ubuntu packages used by this workflow are:

```bash
sudo apt install python3-numpy python3-scipy python3-skimage python3-pil \
  python3-yaml python3-matplotlib python3-networkx
```

### Start hardware on each day

**Car A:**
```bash
bash ~/car2_ws/scripts/car.sh car1 sensors
```

**Car B:**
```bash
bash ~/car2_ws/scripts/car.sh car1 teleop
```

If the corresponding hardware launch is already running, reuse it. The teleop launch also brings up the motor interface. The expected joystick behavior is **hold LB for manual control**, **hold RB for autonomous control**, and **release the active button to stop**. Test the actual behavior with the car secured and the wheels off the ground before driving. Confirm manual steering and stopping. Verify that RB enables the chosen controller and that releasing RB stops it during a stand check. If the car is lifted or moved after starting fusion or localization, put it back on the ground, restart Car C and initialize again before driving. Keep the joystick centered while switching modes and use one control mode at a time.

For manual ROS commands in **Car E**, load this once per terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/car2_ws/install/setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
```

The `car.sh car1 …` commands set this domain automatically. Use the same domain and network discovery on the laptop and Everett’s computer. SSH can work even when ROS discovery does not.

## 2. Monday: build a map of the new venue

1. **Choose a recognizable starting spot and heading.** Place the car flat on the ground. Take a photo facing the same way as the car and note nearby landmarks so Tuesday’s operator can find the spot again. Keep the car still during gyro calibration.
2. In **Car C**, start mapping. The mapping launch also records a bag under `~/car2_ws/bags/` by default. The separate driving command comes later.

   ```bash
   bash ~/car2_ws/scripts/car.sh car1 mapping \
     start_controller:=false wheel_vx_sign:=-1.0
   ```

3. In **Car E**, check that the VESC odometry parameter check reports `Boolean value is: False` and the fusion readiness message says `data: true`. The EKF owns `odom → base_link`. If the first sample says false during calibration, wait with the car still and check again.

   ```bash
   bash ~/car2_ws/scripts/car.sh car1 check
   ```

4. In **Laptop RViz**, open the mapping view:

   ```bash
   source /opt/ros/jazzy/setup.bash
   export ROS_DOMAIN_ID=51
   export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
   unset ROS_LOCALHOST_ONLY
   rviz2 -d ~/car2_replay_ws/src/f1tenth_control/rviz/slam_mapping.rviz
   ```

   Look for `Fixed Frame: map`, the `/map` display and live `/scan` points. As the car moves, the map should fill in around it and the scan should stay near the mapped walls. Inspect the full loop for missing sections, doubled walls or obvious distortion.

5. **Drive a mapping lap.** If you want to demonstrate autonomous exploration, start the Disparity Extender in **Car D**:

   ```bash
   bash ~/car2_ws/scripts/car.sh car1 disparity
   ```

   The wrapper configures 0.55–0.60 m/s. After the stand check, start with a short stretch and one turn before doing a full lap. Watch for reversed steering, abrupt motion or wall contact. If the car stops repeatedly or cannot follow the course, release RB, stop Car D with `Ctrl+C`, and continue the mapping lap with **LB manual control**. Leave Car C running. If the team opts to use MPPI for exploration, Everett handles a **reactive** run before any waypoint CSV exists. Stop the previous controller before changing drivers. Run only one autonomous publisher on `/drive`.

6. **Save before stopping SLAM.** Stop the car, release autonomous control, and stop Car D (or ask Everett to stop any running controller). Keep the car still on the ground and leave **Car C** running until the save finishes. In **Car E**:

   ```bash
   bash ~/car2_ws/scripts/car.sh car1 save-session
   ```

   Wait for both `Session saved:` and `Localization graph:`. Copy the full paths from the output. The session contains `track.yaml`, `track.pgm`, `track.posegraph`, `track.data` and `session.json`. The shorter `save` command only saves the occupancy image and YAML. After a successful save, stop Car C and wait for the bag recorder to close before copying a bag or moving the car.

## 3. Monday: generate the centerline and prepare Tuesday’s files

In **Laptop Files**, outside SSH, enter the Jetson IP and the exact path printed after `Session saved:` (the directory, without the `/track` suffix). Keep using this same terminal so the variables remain available:

```bash
read -rp 'Car 1 Jetson IP address: ' CAR_IP
read -rp 'Session saved directory from the Jetson: ' CAR_SESSION
RESULT_DIR="$HOME/Downloads/car1_results/$(basename "$CAR_SESSION")"
mkdir -p "$RESULT_DIR"
scp "orin@$CAR_IP:$CAR_SESSION/track.yaml" \
    "orin@$CAR_IP:$CAR_SESSION/track.pgm" \
    "orin@$CAR_IP:$CAR_SESSION/track.posegraph" \
    "orin@$CAR_IP:$CAR_SESSION/track.data" \
    "orin@$CAR_IP:$CAR_SESSION/session.json" "$RESULT_DIR/"
```

Check that the transfer finished, then generate the path in that folder. The command below produces a **counterclockwise** loop. Change `ccw` to `cw` if Tuesday’s run is clockwise.

```bash
python3 ~/car2_replay_ws/src/f1tenth_control/scripts/extract_centerline.py \
  "$RESULT_DIR/track.yaml" --output-dir "$RESULT_DIR" --direction ccw
xdg-open "$RESULT_DIR/centerline_preview.png"
cat "$RESULT_DIR/centerline_report.json"
```

Check that the preview shows one closed loop through clear track space, in the intended direction, and that `clearance_check_passed` is `true`. It checks distance from the centerline to mapped obstacles. It does not validate the full vehicle footprint. Orange markers indicate turns above the estimated steering threshold. Show any such sections to Everett and verify them during a short test before attempting the full demo. If the path crosses a barrier, uses the wrong loop, or cannot be extracted, revisit the map and remap if needed. Leave the tracked baseline files in `race_track/` available for the old venue.

After reviewing the preview, put the CSV and its report next to the matching graph already on the car:

```bash
scp "$RESULT_DIR/centerline_waypoints.csv" \
    "$RESULT_DIR/centerline_preview.png" \
    "$RESULT_DIR/centerline_report.json" "orin@$CAR_IP:$CAR_SESSION/"
printf 'Tuesday graph: %s/track\nTuesday CSV on Jetson: %s/centerline_waypoints.csv\n' \
  "$CAR_SESSION" "$CAR_SESSION"
```

**Before leaving Monday**, keep a backup of the complete laptop result folder. In your team notes, record the two printed paths, the actual car IP, the direction (CW/CCW), and a photo of the starting position and heading. If Everett runs MPPI on a separate computer, give him the CSV from **this same session** and confirm his local path to it. A successful waypoint file is a headerless `x_m,y_m,yaw_deg` CSV. Keep it paired with the graph that produced its coordinate frame.

## 4. Tuesday: initialize localization on Monday’s map

Start Car A and Car B as above. Place the car in a recognizable spot facing the intended driving direction. Keep it still while the gyro calibrates. Leave the mapping and disparity launches off.

In **Car C**, enter the full path from Monday’s `Localization graph:` line. The value ends in `/track`. That is the common prefix of `.posegraph` and `.data`.

```bash
read -rp 'Monday localization graph path (ending in /track): ' GRAPH
bash ~/car2_ws/scripts/car.sh car1 localization \
  graph:="$GRAPH" auto_initial_pose:=false \
  wheel_vx_sign:=-1.0 ekf_frequency:=50.0
```

Use this **manual initial pose** mode when the start position or heading may differ from Monday. If the car is truly at the saved map’s `(0,0,0)` pose, the alternative is `auto_initial_pose:=true initial_x:=0.0 initial_y:=0.0 initial_yaw:=0.0` in the same launch. This uses the map’s origin and heading. A similar-looking spot or a flipped car is reason to use the manual mode.

In **Laptop RViz**, load the same ROS settings as Monday, but open the localization view:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=51
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
rviz2 -d ~/car2_replay_ws/src/f1tenth_control/rviz/slam_localization.rviz
```

1. Wait for Car C to print **`SLAM is ready. Set the initial position and heading with RViz 2D Pose Estimate.`** In manual mode, click **2D Pose Estimate**, press down where the car actually sits on the map, drag in the direction the **front of the car** faces, then release. The arrow gives SLAM an initial guess.
2. Check that the live scan lines up with the mapped walls and that the pose points along the intended direction. If it is off, keep the controller stopped, set a better pose, and check alignment again.
3. In **Car E**, using the ROS environment from step 1, check both outputs. If either command waits, press `Ctrl+C` and use the troubleshooting table.

   ```bash
   ros2 topic echo /localization/ready --once
   ros2 topic echo /localization/pose --once
   ```

   Continue when readiness is **`data: true`**, the pose header says **`frame_id: map`**, and the scan alignment looks right. A ready flag confirms the required data is available. The RViz overlay is the check for alignment with the actual track.

## 5. Hand over to Everett and finish the demo

Tell Everett: **“Car 1, domain 51. Localization is ready and the scan aligns with Monday’s map. Use Monday’s centerline CSV in waypoint mode. Disparity is stopped.”** Send him the exact CSV path on his machine. If MPPI runs elsewhere, confirm his computer can see `/localization/pose` and `/localization/ready`. Leave LiDAR, teleop and localization running.

Everett starts and monitors MPPI. The joystick operator handles enable and stop, and starts with the short test agreed with Everett before running the planned demo. If tracking looks wrong or the pose jumps, release RB and ask Everett to stop MPPI. Recheck localization before restarting.

At the end, release RB and stop MPPI first. If needed, with no autonomous controller running, issue zero commands from **Car E**:

```bash
bash ~/car2_ws/scripts/car.sh car1 stop
```

Stop Car C. If a bag was recording, allow it to finish writing. Shut down the hardware terminals you started when the team is done with the car.

## If something gets stuck

| Symptom | What to check first |
|---|---|
| `Cannot find /vesc_to_odom_node` | Confirm Car B is still running on the same Jetson, check its logs, and verify domain 51. If the node exists but `publish_tf` is true, confirm the active teleop configuration before starting fusion. |
| `/fusion/ready` stays false | Keep the car still during calibration. Check that `/odom` and `/sensors/imu/raw` are arriving. If fusion lost data after it became ready, stop driving and restart Car C once the hardware data is back. |
| No `/scan` or RViz sees nothing | Check Car A logs. In Car E run `ros2 topic hz /scan`. If the Jetson sees scans but the laptop does not, check domain 51, the network and ROS discovery on both computers. |
| `queue is full` repeats or no map/pose | Check Car C logs and that `odom → laser` exists with `ros2 run tf2_ros tf2_echo odom laser`. For cross-computer RViz or MPPI, check machine clocks as well as discovery. Verify Car C is in the intended mode before restarting it. |
| Localization never gets ready after clicking RViz | Wait for the manual-pose prompt, then click again in the correct map location and heading. Check `ros2 run tf2_ros tf2_echo map base_link` and whether the scan matches the walls. |
| Graph file missing | Compare the prefix with Monday’s printed line. Both `track.posegraph` and `track.data` must be in the same session directory on the Jetson. |
| Car receives commands but will not move | Check the active controller with `ros2 topic info /drive -v`, then verify the joystick enable and which mux output the VESC command node subscribes to. Ask Everett to check readiness in waypoint mode. |
| The layout changed again on Tuesday | Recheck the map against the physical layout. If walls or barriers have moved enough that Monday’s map and route no longer match, repeat Monday’s workflow for the current layout. |

The command paths and launch arguments in this guide were checked against the demo branch. Monday’s new map and Tuesday’s run need to be checked on site.
