"""Live fusion + SLAM + controller, with explicit per-car wheel direction."""
import os
from datetime import datetime
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from f1tenth_control.car_profiles import get_profile
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def configure(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    car = value('car')
    profile = get_profile(car)
    if os.environ.get('ROS_DOMAIN_ID', '0') != str(profile['domain']):
        raise RuntimeError(f"{car} requires ROS_DOMAIN_ID={profile['domain']}; use scripts/car.sh")
    share = Path(get_package_share_directory('f1tenth_control'))
    sign = value('wheel_vx_sign') or str(profile['wheel_vx_sign'])
    if sign not in ('1', '+1', '1.0', '+1.0', '-1', '-1.0'):
        raise ValueError('wheel_vx_sign must be +1 or -1')
    actions = [LogInfo(msg=f'{car}: wheel vx sign {sign}; controller 0.50--0.60 m/s unless overridden. Verify forward wheel velocity and body CCW yaw before driving.'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/car2_fusion_mapping.launch.py')),
            launch_arguments=({key: value(key) for key in ('imu_topic', 'gyro_units', 'imu_frame_override',
                'min_speed', 'max_speed', 'start_controller', 'ekf_frequency')} | {'wheel_vx_sign': sign}).items())]
    if value('record_bag').lower() == 'true':
        directory = Path(value('bag_dir')).expanduser()
        directory.mkdir(parents=True, exist_ok=True)
        name = directory/f"{car}_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}"
        actions.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', str(name),
            '/scan', '/odom', value('imu_topic'), '/joy', '/teleop', '/drive', '/ackermann_cmd',
            '/fusion/wheel_odom', '/fusion/imu', '/fusion/ready', '/odometry/filtered',
            '/tf', '/tf_static', '/diagnostics'], output='screen'))
    return actions


def generate_launch_description():
    defaults = dict(car='car1', imu_topic='/sensors/imu/raw', gyro_units='deg_s',
        imu_frame_override='base_link', wheel_vx_sign='', ekf_frequency='20.0',
        min_speed='0.50', max_speed='0.60', start_controller='true', record_bag='true',
        bag_dir=str(Path.home()/'car2_ws/bags'))
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k,v in defaults.items()]
                             + [OpaqueFunction(function=configure)])
