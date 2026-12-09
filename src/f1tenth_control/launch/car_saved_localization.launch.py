"""Restart fusion + SLAM localization from a serialized graph after carrying the car."""
import os
from pathlib import Path
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from f1tenth_control.car_profiles import get_profile
from f1tenth_control.session_config import localization_params
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def configure(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    profile = get_profile(value('car'))
    if os.environ.get('ROS_DOMAIN_ID', '0') != str(profile['domain']):
        raise ValueError('Wrong ROS_DOMAIN_ID; start using scripts/car.sh')
    share = Path(get_package_share_directory('f1tenth_control'))
    slam_share = Path(get_package_share_directory('slam_toolbox'))
    params = localization_params(slam_share/'config/mapper_params_localization.yaml',
                                 share/'config/f1_slam.yaml', value('graph'),
                                 [float(value(k)) for k in ('initial_x', 'initial_y', 'initial_yaw')])
    with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', prefix='car_slam_', delete=False) as f:
        yaml.safe_dump(params, f)
        filename = f.name

    def cleanup(ctx):
        Path(filename).unlink(missing_ok=True)
        return []

    return [
        LogInfo(msg='Saved graph localization: fusion starts first. SLAM activates after the '
                'EKF transform covers the lidar, then /initialpose is published once at '
                'initial_x/y/yaw. Start MPPI only after /localization/pose is publishing.'),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/car_fusion.launch.py')),
            launch_arguments={k: value(k) for k in ('imu_topic', 'odom_topic', 'imu_frame_override',
                'gyro_units', 'wheel_vx_sign', 'ekf_frequency')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(slam_share/'launch/localization_launch.py')),
            launch_arguments={'slam_params_file': filename, 'use_sim_time': 'false',
                              'autostart': 'false', 'use_lifecycle_manager': 'false'}.items()),
        Node(package='f1tenth_control', executable='slam_pose', output='screen',
             parameters=[{'require_initial_pose': ParameterValue(LaunchConfiguration('require_initial_pose'), value_type=bool)}]),
        Node(package='f1tenth_control', executable='localization_startup', output='screen',
             parameters=[{'initial_x': float(value('initial_x')),
                          'initial_y': float(value('initial_y')),
                          'initial_yaw': float(value('initial_yaw'))}]),
    ]


def generate_launch_description():
    defaults = dict(car='car1', imu_topic='/sensors/imu/raw', odom_topic='/odom',
                    imu_frame_override='base_link', gyro_units='deg_s', wheel_vx_sign='-1.0',
                    ekf_frequency='20.0', require_initial_pose='true', initial_x='0.0', initial_y='0.0', initial_yaw='0.0')
    return LaunchDescription([
        DeclareLaunchArgument('graph', description='Absolute saved track prefix (.posegraph + .data)'),
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        OpaqueFunction(function=configure),
    ])
