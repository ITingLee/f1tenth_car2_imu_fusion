"""Start fusion + mapping on an already running car2 hardware stack."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('f1tenth_control')
    return LaunchDescription([
        DeclareLaunchArgument('imu_topic', description='Required: verified car2 sensor_msgs/msg/Imu topic'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('imu_frame_override', default_value='',
                              description='Use only for empty IMU header.frame_id; verified mounting TF required'),
        DeclareLaunchArgument('gyro_units', default_value='rad_s', choices=['rad_s', 'deg_s'],
                              description='Verify the installed driver units; some VESC drivers use deg/s'),
        DeclareLaunchArgument('wheel_vx_sign', default_value='1.0'),
        DeclareLaunchArgument('ekf_frequency', default_value='20.0'),
        DeclareLaunchArgument('min_speed', default_value='0.50'),
        DeclareLaunchArgument('max_speed', default_value='0.60'),
        DeclareLaunchArgument('start_controller', default_value='false'),
        Node(package='f1tenth_control', executable='fusion_inputs', output='screen',
             parameters=[{'imu_topic': ParameterValue(LaunchConfiguration('imu_topic'), value_type=str),
                          'odom_topic': ParameterValue(LaunchConfiguration('odom_topic'), value_type=str),
                          'imu_frame_override': ParameterValue(LaunchConfiguration('imu_frame_override'), value_type=str),
                          'gyro_units': ParameterValue(LaunchConfiguration('gyro_units'), value_type=str),
                          'wheel_vx_sign': ParameterValue(LaunchConfiguration('wheel_vx_sign'), value_type=float)}]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', parameters=[os.path.join(share, 'config', 'car2_ekf.yaml'),
                                         {'frequency': ParameterValue(LaunchConfiguration('ekf_frequency'), value_type=float)}]),
        # Use the installed official launch so lifecycle activation matches the ROS release.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': os.path.join(share, 'config', 'f1_slam.yaml'),
                              'use_sim_time': 'false', 'autostart': 'true'}.items()),
        Node(package='f1tenth_control', executable='disparity_extender', output='screen',
             condition=IfCondition(LaunchConfiguration('start_controller')),
             parameters=[{'require_fusion_ready': True,
                          'min_speed': ParameterValue(LaunchConfiguration('min_speed'), value_type=float),
                          'max_speed': ParameterValue(LaunchConfiguration('max_speed'), value_type=float)}]),
    ])
