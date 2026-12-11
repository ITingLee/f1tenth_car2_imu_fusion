"""Existing wheel/IMU bridge and EKF, without mapping or any controller."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('f1tenth_control'))
    defaults = dict(imu_topic='/sensors/imu/raw', odom_topic='/odom',
                    imu_frame_override='base_link', gyro_units='deg_s',
                    wheel_vx_sign='-1.0', ekf_frequency='20.0')
    inputs = {key: ParameterValue(LaunchConfiguration(key), value_type=str)
              for key in ('imu_topic', 'odom_topic', 'imu_frame_override', 'gyro_units')}
    inputs['wheel_vx_sign'] = ParameterValue(LaunchConfiguration('wheel_vx_sign'), value_type=float)
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()],
        Node(package='f1tenth_control', executable='fusion_inputs', output='screen',
             parameters=[inputs]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', parameters=[str(share/'config/car2_ekf.yaml'), {
                 'frequency': ParameterValue(LaunchConfiguration('ekf_frequency'), value_type=float),
                 'use_sim_time': False}]),
    ])
