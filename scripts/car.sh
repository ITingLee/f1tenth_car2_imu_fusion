#!/usr/bin/env bash
set -euo pipefail
car=${1:?Usage: bash scripts/car.sh car1|car2 sensors|teleop|mapping|fusion|localization|disparity|stop|save-session|slam_pose|check|record|save|centerline}
action=${2:?Specify an action}
shift 2
case "$car" in car1) export ROS_DOMAIN_ID=51;; car2) export ROS_DOMAIN_ID=52;; *) echo 'Choose car1 or car2'; exit 2;; esac
# Avoid inheriting offline localhost-only discovery restrictions.
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/car2_ws/install/setup.bash"
case "$action" in
  sensors) exec ros2 launch f1tenth_control sensors_launch.py start_cam:=false start_lidar:=true "$@";;
  teleop) exec ros2 launch f1tenth_control teleop.launch.py "$@";;
esac
source "$root/install/local_setup.bash"
set -u
case "$action" in
  slam_pose) exec ros2 run f1tenth_control slam_pose "$@";;
  mapping|fusion|localization)
    # The CLI default wait is 1s, which reports "Node not found" while teleop is still being discovered.
    if ! tf_setting=$(timeout 20s ros2 param get --timeout 15 /vesc_to_odom_node publish_tf); then
      echo "Cannot find /vesc_to_odom_node on ROS_DOMAIN_ID=${ROS_DOMAIN_ID}. Start teleop first: bash scripts/car.sh ${car} teleop"; exit 1
    fi
    if [[ "$tf_setting" != *'Boolean value is: False'* ]]; then
      echo 'Stop: publish_tf must be False before starting EKF. Do not run two odom TF publishers.'; exit 1
    fi
    if ! nodes=$(timeout 8s ros2 node list); then
      echo 'Cannot check existing nodes; inspect ROS discovery before starting.'; exit 1
    fi
    if printf '%s\n' "$nodes" | grep -Eq '(^|/)(slam_toolbox|ekf_filter_node|fusion_inputs|amcl)$'; then
      echo 'Stop the previous mapping/fusion/localization launch before switching modes.'; exit 1
    fi
    case "$action" in
      fusion) exec ros2 launch f1tenth_control car_fusion.launch.py wheel_vx_sign:=-1.0 "$@";;
      localization) exec ros2 launch f1tenth_control car_saved_localization.launch.py car:="$car" "$@";;
      mapping) exec ros2 launch f1tenth_control car_mapping.launch.py car:="$car" bag_dir:="$root/bags" start_controller:=false "$@";;
    esac;;
  disparity)
    if ! nodes=$(timeout 8s ros2 node list); then
      echo 'Cannot check running controllers.'; exit 1
    fi
    if printf '%s\n' "$nodes" | grep -Eq '(^|/)(disparity_extender|hardware_controller|controller)$'; then
      echo 'Another controller is already running; stop it before starting disparity.'; exit 1
    fi
    exec ros2 run f1tenth_control disparity_extender --ros-args -p min_speed:=0.55 -p max_speed:=0.60 "$@";;
  stop)
    echo 'Stop the autonomous controller first; this sends zero commands but cannot override another publisher.'
    exec ros2 topic pub /drive ackermann_msgs/msg/AckermannDriveStamped '{drive: {speed: 0.0, steering_angle: 0.0}}' --times 5 --rate 10;;
  save-session)
    exec ros2 run f1tenth_control save_session "$root/maps/${car}_session_$(date +%Y%m%d_%H%M%S)";;
  check)
    ros2 param get /vesc_to_odom_node publish_tf
    timeout 5s ros2 topic echo /fusion/ready --once
    echo 'Forward test: fused linear.x should be positive. Body CCW rotation: fused angular_velocity.z should be positive.'
    ;;
  record)
    mkdir -p "$root/bags"
    exec ros2 bag record -o "$root/bags/${car}_$(date +%Y%m%d_%H%M%S)" /scan /odom /sensors/imu/raw /joy /teleop /drive /ackermann_cmd /fusion/wheel_odom /fusion/imu /fusion/ready /odometry/filtered /tf /tf_static /diagnostics "$@";;
  save)
    destination="$root/maps/${car}_$(date +%Y%m%d_%H%M%S)"
    mkdir -p "$destination"
    ros2 run nav2_map_server map_saver_cli -f "$destination/track"
    echo "Saved map: $destination/track.yaml"
    ;;
  centerline) exec python3 "$root/src/f1tenth_control/scripts/extract_centerline.py" "$@";;
  *) echo 'Unknown action'; exit 2;;
esac
