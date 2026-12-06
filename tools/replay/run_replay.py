#!/usr/bin/env python3
"""Launch an isolated, one-pass ROS Jazzy replay of the verified attached MCAP."""
import argparse
import hashlib
import os
from pathlib import Path
import sys

BAG_SHA256 = 'edb02a935ffb501b983e2335307a63bde192fff41f6af1adfd3e862c6ee41fd8'
SENSOR_TOPICS = ['/scan', '/odom', '/sensors/imu/raw', '/tf_static']


def validate_bag(folder):
    folder = Path(folder).expanduser().resolve()
    if not (folder / 'metadata.yaml').is_file():
        raise ValueError('Point to the extracted bag folder containing metadata.yaml, not the ZIP.')
    mcaps = list(folder.glob('*.mcap'))
    if len(mcaps) != 1:
        raise ValueError('This kit expects the one MCAP in car2_debug_20261205_183014.')
    if hashlib.sha256(mcaps[0].read_bytes()).hexdigest() != BAG_SHA256:
        raise ValueError('Different bag: stationary-tail bias must be re-estimated; refusing to reuse it.')
    return folder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path, help='Extracted car2_debug_20261205_183014 folder')
    parser.add_argument('--flip-wheel-vx', action='store_true', help='Offline comparison: reverse only wheel vx entering fusion')
    parser.add_argument('--rviz', action='store_true', help='Also start RViz (configure Map and LaserScan manually)')
    parser.add_argument('--no-slam', action='store_true', help='Isolate fusion/controller without mapping')
    args = parser.parse_args()
    try:
        bag = validate_bag(args.bag)
    except ValueError as exc:
        parser.error(str(exc))
    # Always isolate replay. No motor/teleop/mux nodes are launched.
    os.environ['ROS_DOMAIN_ID'] = '152'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['OPENBLAS_NUM_THREADS'] = '1'
    os.environ['OMP_NUM_THREADS'] = '1'
    try:
        from ament_index_python.packages import get_package_share_directory
        from launch import LaunchDescription, LaunchService
        from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction, RegisterEventHandler, LogInfo
        from launch.event_handlers import OnProcessExit
        from launch.launch_description_sources import PythonLaunchDescriptionSource
        from launch_ros.actions import Node
    except ImportError:
        parser.error('Source /opt/ros/jazzy/setup.bash and your replay workspace install/setup.bash first.')
    here = Path(__file__).resolve().parent
    share = Path(get_package_share_directory('f1tenth_control'))
    actions = [
        ExecuteProcess(cmd=[sys.executable, str(here/'replay_fusion.py'),
                            *(['--flip-wheel-vx'] if args.flip_wheel_vx else []), '--ros-args',
                            '-p', 'use_sim_time:=true', '-p', 'imu_topic:=/sensors/imu/raw',
                            '-p', 'gyro_units:=deg_s', '-p', 'imu_frame_override:=base_link'],
                       output='screen'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[str(share/'config/car2_ekf.yaml'),
                         {'use_sim_time': True, 'frequency': 20.0}], output='screen'),
        Node(package='f1tenth_control', executable='disparity_extender',
             parameters=[{'use_sim_time': True, 'require_fusion_ready': True,
                          'min_speed': 0.35, 'max_speed': 0.45}],
             remappings=[('/drive', '/offline/drive')], output='screen'),
    ]
    if not args.no_slam:
        slam_share = Path(get_package_share_directory('slam_toolbox'))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam_share/'launch/online_async_launch.py')),
            launch_arguments={'use_sim_time': 'true', 'autostart': 'true',
                              'slam_params_file': str(here/'replay_slam.yaml')}.items()))
    if args.rviz:
        actions.append(Node(package='rviz2', executable='rviz2',
                            parameters=[{'use_sim_time': True}], output='screen'))
    player = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', str(bag), '--clock', '100',
             '--disable-keyboard-controls', '--topics', *SENSOR_TOPICS], output='screen')
    def playback_finished(event, context):
        result = ('PLAYBACK FINISHED. Map remains available; stopping warnings after this point are expected.'
                  if event.returncode == 0 else 'PLAYBACK FAILED. Check the player error above.')
        return [LogInfo(msg=result)]
    actions.append(RegisterEventHandler(OnProcessExit(target_action=player, on_exit=playback_finished)))
    actions.append(TimerAction(period=8.0, actions=[player]))
    print('Wheel vx comparison: ' + ('REVERSED' if args.flip_wheel_vx else 'ORIGINAL'), flush=True)
    print('Offline Domain=152; playback starts in 8 seconds; computed commands: /offline/drive', flush=True)
    print('One pass only. Do not pause, seek or loop: steady-clock safety checks intentionally remain active.', flush=True)
    print('At bag end ready will expire; this is expected. Ctrl+C to stop all nodes.', flush=True)
    service = LaunchService(argv=[])
    service.include_launch_description(LaunchDescription(actions))
    return service.run()


if __name__ == '__main__':
    sys.exit(main())
