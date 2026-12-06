#!/usr/bin/env python3
"""Replay-only adapter for the verified 2026-12-05 bag; never install on car."""
import argparse
import copy
import os
import rclpy
from rclpy.executors import ExternalShutdownException
from f1tenth_control.fusion_inputs import FusionInputs

BIAS_RAD_S = 0.009552453221464547
VAR_RAD_S2 = 0.005957639674113831 ** 2


class ReplayFusion(FusionInputs):
    def __init__(self, flip_wheel_vx=False):
        self.flip_wheel_vx = flip_wheel_vx
        super().__init__()

    def odom_cb(self, msg):
        if self.flip_wheel_vx:
            msg = copy.deepcopy(msg)
            msg.twist.twist.linear.x *= -1.0
            # Covariance of transformed twist: D C D^T, D=diag(-1,1,1,1,1,1).
            for j in range(1, 6):
                msg.twist.covariance[j] *= -1.0
                msg.twist.covariance[6*j] *= -1.0
        super().odom_cb(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--flip-wheel-vx', action='store_true')
    options, ros_args = parser.parse_known_args()
    if os.environ.get('ROS_DOMAIN_ID') != '152' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        raise RuntimeError('Use run_replay.py: this adapter requires isolated offline Domain 152.')
    rclpy.init(args=ros_args)
    node = ReplayFusion(options.flip_wheel_vx)
    node.get_logger().warning('OFFLINE wheel vx sign: ' + ('REVERSED for comparison' if options.flip_wheel_vx else 'ORIGINAL'))
    if not node.get_parameter('use_sim_time').value:
        node.destroy_node()
        rclpy.try_shutdown()
        raise RuntimeError('Replay adapter requires use_sim_time=true. Do not run on a vehicle.')
    # Estimate from the attached bag's 45.01--47.43 s stationary tail, 122 gyro samples.
    # Deliberate look-ahead calibration: useful for offline debugging, not causal/live validation.
    node.cal.bias = BIAS_RAD_S
    node.cal.variance = VAR_RAD_S2
    node.get_logger().warning('OFFLINE: using bias estimated from this bag stationary tail; not a live startup calibration.')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
