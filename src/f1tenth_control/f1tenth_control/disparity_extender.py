#!/usr/bin/env python3
import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
import time


class DisparityExtender(Node):
    def __init__(self):
        super().__init__('disparity_extender')

        for key, value in dict(require_fusion_ready=True, max_speed=0.60,
                               min_speed=0.50, max_steering_angle=0.26,
                               front_stop_distance=0.55, side_target_clearance=0.45,
                               side_stop_distance=0.22, side_steering_gain=0.65,
                               side_max_correction=0.08).items():
            self.declare_parameter(key, value)
        self.require_fusion_ready = self.get_parameter('require_fusion_ready').value
        self.fusion_ok = False
        self.fusion_received = -float('inf')
        self.create_subscription(Bool, '/fusion/ready', self.fusion_callback, 1)
        self.last_scan_stamp_ns = None
        self.car_width = 0.35
        self.safety_margin = 0.18          # 折衷安全邊距，兼顧防切角與通道寬度
        self.bubble_radius = self.car_width / 2.0 + self.safety_margin
        self.disparity_threshold = 0.25
        self.min_stop_distance = 0.45

        self.max_lookahead = 2.2           # 限制前瞻距離，提早入彎
        self.steering_gain = 1.60          # 轉向放大倍率，解決實體車轉向角度不夠的問題
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.max_steering_angle = float(self.get_parameter('max_steering_angle').value)
        self.front_stop_distance = float(self.get_parameter('front_stop_distance').value)
        for key in ('side_target_clearance', 'side_stop_distance',
                    'side_steering_gain', 'side_max_correction'):
            setattr(self, key, float(self.get_parameter(key).value))
        if (not np.all(np.isfinite([self.side_target_clearance, self.side_stop_distance,
                                    self.side_steering_gain, self.side_max_correction]))
                or not self.car_width/2 < self.side_stop_distance < self.side_target_clearance
                or not 0 <= self.side_steering_gain <= 2.
                or not 0 <= self.side_max_correction <= 0.15):
            raise ValueError('Invalid side-clearance parameters')
        if (not np.all(np.isfinite([self.min_speed, self.max_speed, self.max_steering_angle, self.front_stop_distance]))
                or not 0 <= self.min_speed <= self.max_speed
                or not 0 < self.max_steering_angle <= 0.4189 or self.front_stop_distance < 0.45):
            raise ValueError('Invalid speed, steering or front-stop parameters')
        self.prev_steering = 0.0
        self.steering_alpha = 0.80         # 提高轉向反應速度

        self.scan_timeout_ns = 250_000_000
        self.last_scan_ns = None
        self.watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)

        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, scan_qos
        )
        self.watchdog_timer = self.create_timer(
            0.05, self.check_scan_timeout, clock=self.watchdog_clock
        )
        self.get_logger().info(f'Disparity Extender initialized: speed {self.min_speed:.2f}--{self.max_speed:.2f} m/s; fusion and scan watchdogs active.')

    def fusion_callback(self, msg):
        self.fusion_ok = bool(msg.data)
        self.fusion_received = time.monotonic()

    def fusion_available(self):
        return (not self.require_fusion_ready or
                (self.fusion_ok and time.monotonic()-self.fusion_received < 0.3))

    def publish_drive(self, steering_angle: float, speed: float):
        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.header.frame_id = 'base_link'
        drive_msg.drive.steering_angle = float(steering_angle)
        drive_msg.drive.speed = float(speed)
        self.drive_pub.publish(drive_msg)

    def stop(self, reason: str):
        self.prev_steering = 0.0
        self.publish_drive(0.0, 0.0)
        self.get_logger().warning(reason, throttle_duration_sec=1.0)

    def check_scan_timeout(self):
        now_ns = self.watchdog_clock.now().nanoseconds
        if not self.fusion_available():
            self.stop('Fusion not ready or heartbeat lost. Stopping.')
            return
        if self.last_scan_ns is None or now_ns - self.last_scan_ns >= self.scan_timeout_ns:
            self.stop('LiDAR scan timed out. Stopping.')

    def scan_callback(self, scan_msg: LaserScan):
        if not self.fusion_available():
            self.stop('Fusion not ready. Stopping.')
            return
        stamp_ns = scan_msg.header.stamp.sec*1_000_000_000 + scan_msg.header.stamp.nanosec
        age_ns = self.get_clock().now().nanoseconds-stamp_ns
        if (stamp_ns <= 0 or age_ns < -50_000_000 or age_ns > self.scan_timeout_ns
                or (self.last_scan_stamp_ns is not None and stamp_ns <= self.last_scan_stamp_ns)):
            self.stop('Stale, future or non-increasing scan timestamp. Stopping.')
            return
        self.last_scan_stamp_ns = stamp_ns
        self.last_scan_ns = self.watchdog_clock.now().nanoseconds
        raw_ranges = np.asarray(scan_msg.ranges, dtype=np.float32)
        angle_min = scan_msg.angle_min
        angle_inc = scan_msg.angle_increment
        range_min = scan_msg.range_min
        range_max = scan_msg.range_max

        if (
            raw_ranges.size == 0
            or not np.all(np.isfinite([angle_min, angle_inc, range_min, range_max]))
            or angle_inc <= 0.0
            or not 0.0 <= range_min < range_max
        ):
            self.stop('Empty scan or invalid LiDAR scan metadata. Stopping.')
            return

        angles = angle_min + np.arange(raw_ranges.size) * angle_inc
        forward = np.abs(angles) <= np.deg2rad(85.0)
        angles = angles[forward]
        raw_ranges = raw_ranges[forward]

        # 允許在 +/- 82 度內尋找最空曠的缺口方向
        reachable = np.flatnonzero(np.abs(angles) <= np.deg2rad(82.0))
        if reachable.size == 0:
            self.stop('No beams in search range. Stopping.')
            return

        finite_hit = (
            np.isfinite(raw_ranges)
            & (raw_ranges > 0.0)
            & (raw_ranges >= range_min)
            & (raw_ranges <= range_max)
        )
        no_return = np.isposinf(raw_ranges)
        too_close = np.isneginf(raw_ranges) | (
            (raw_ranges > 0.0) & (raw_ranges < range_min)
        )
        usable_count = np.count_nonzero(finite_hit | no_return)
        if not np.any(finite_hit) or 2 * usable_count <= raw_ranges.size:
            self.stop('LiDAR scan has insufficient usable returns. Stopping.')
            return

        ranges = np.where(finite_hit, raw_ranges, 0.0)
        ranges[no_return] = range_max
        proc_ranges = np.minimum(ranges, self.max_lookahead)

        disparities = np.flatnonzero(np.abs(np.diff(ranges)) > self.disparity_threshold)
        for idx in disparities:
            r1, r2 = ranges[idx], ranges[idx + 1]
            if r1 < r2:
                near_idx, near_dist, direction = idx, r1, 1
            else:
                near_idx, near_dist, direction = idx + 1, r2, -1

            if near_dist == 0.0 and not too_close[near_idx]:
                continue

            if near_dist <= self.bubble_radius:
                span = np.pi / 2.0
            else:
                span = np.arcsin(self.bubble_radius / near_dist)
            if span >= proc_ranges.size * angle_inc:
                ray_count = proc_ranges.size
            else:
                ray_count = int(np.ceil(span / angle_inc))
            if direction > 0:
                affected = slice(near_idx + 1, near_idx + 1 + ray_count)
            else:
                affected = slice(max(0, near_idx - ray_count), near_idx)
            affected_ranges = proc_ranges[affected]
            np.minimum(affected_ranges, min(near_dist, self.max_lookahead), out=affected_ranges)

        best_distance = np.max(proc_ranges[reachable])
        if best_distance < self.min_stop_distance:
            self.stop('No reachable beam has enough clearance. Stopping.')
            return

        # A median across separate openings can land on the obstacle between them.
        best = reachable[proc_ranges[reachable] >= best_distance - 0.15]
        groups = np.split(best, np.flatnonzero(np.diff(best) != 1) + 1)
        group = max(groups, key=lambda g: (len(g), -abs(float(angles[g[len(g)//2]])-self.prev_steering)))
        target_idx = int(group[len(group)//2])
        raw_steering = float(np.clip(float(angles[target_idx])*self.steering_gain,
                                     -self.max_steering_angle, self.max_steering_angle))

        # Measured lateral clearance, not raw slant range. Symmetric wall response
        # avoids hard-coding a right bias that would harm right-hand turns.
        left, right = self.side_clearances(angles, raw_ranges, finite_hit)
        if min(left, right) <= self.side_stop_distance:
            self.stop('Side wall too close to vehicle. Stopping.')
            return
        correction = self.side_correction(left, right)
        raw_steering = float(np.clip(raw_steering+correction,
                                     -self.max_steering_angle, self.max_steering_angle))

        front_cone = np.abs(angles) <= np.deg2rad(15.0)
        if not np.any(front_cone) or np.min(ranges[front_cone]) <= self.front_stop_distance:
            self.stop('Front clearance below stop threshold. Stopping.')
            return

        steering_angle = self.steering_alpha * raw_steering + (1.0 - self.steering_alpha) * self.prev_steering
        steering_angle = float(np.clip(steering_angle, -self.max_steering_angle, self.max_steering_angle))
        self.prev_steering = steering_angle

        steer_ratio = abs(steering_angle) / self.max_steering_angle
        speed = self.max_speed - steer_ratio * (self.max_speed - self.min_speed)
        if abs(correction) > 0.01:
            speed = min(speed, self.min_speed)

        self.publish_drive(steering_angle, speed)

    @staticmethod
    def side_clearances(angles, ranges, valid):
        clearances = []
        for sign in (1., -1.):
            sector = valid & (sign*angles >= np.deg2rad(55)) & (sign*angles <= np.deg2rad(85))
            lateral = np.abs(ranges[sector]*np.sin(angles[sector]))
            # Require several hits; a single stray return must not steer the car.
            clearances.append(float(np.percentile(lateral, 20)) if lateral.size >= 3 else float('inf'))
        return clearances

    def side_correction(self, left, right):
        left_error = max(0., self.side_target_clearance-left)
        right_error = max(0., self.side_target_clearance-right)
        return float(np.clip(self.side_steering_gain*(right_error-left_error),
                             -self.side_max_correction, self.side_max_correction))


def main(args=None):
    rclpy.init(args=args)
    node = DisparityExtender()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_drive(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
