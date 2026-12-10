"""Expose the running SLAM TF as a stamped map pose; never command the car."""
import copy
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener


class SlamPose(Node):
    def __init__(self):
        super().__init__('slam_pose')
        defaults = dict(publish_frequency=20.0, odom_timeout=0.3,
                        fusion_timeout=0.5, scan_timeout=0.5)
        self.p = {}
        for key, default in defaults.items():
            self.declare_parameter(key, default)
            value = float(self.get_parameter(key).value)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{key} must be positive and finite')
            self.p[key] = value
        self.declare_parameter('require_initial_pose', False)
        self.require_initial_pose = bool(self.get_parameter('require_initial_pose').value)
        self.initial_pose_ns = None
        self.initial_pose_matched = not self.require_initial_pose
        # Once the map TF stamp moves past the origin pose, a frozen transform must stop publication.
        self.map_tf_advanced = False
        self.initial_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.initial_cb, 1)
        self.slam_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/pose', self.slam_cb, 5)
        self.odom = None
        self.odom_arrival = None
        self.fusion_arrival = None
        self.fusion_ok = False
        self.scan_stamp_ns = None
        self.scan_arrival = None
        self.last_published_stamp = None
        self.last_status = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pose_pub = self.create_publisher(PoseStamped, '/localization/pose', 1)
        self.ready_pub = self.create_publisher(Bool, '/localization/ready', 1)
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self.odom_cb, 5)
        self.fusion_sub = self.create_subscription(Bool, '/fusion/ready', self.fusion_cb, 1)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.timer = self.create_timer(1.0/self.p['publish_frequency'], self.tick)
        self.get_logger().info(
            'Using existing map -> odom -> base_link TF. Use the same mapping session '
            'or reload its saved pose graph. Ready indicates fresh data, not localization accuracy.')

    def odom_cb(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            self.odom = None
            return
        stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        # Repeated packets must not keep the source alive.
        if self.odom is not None:
            previous = (self.odom.header.stamp.sec*1_000_000_000
                        + self.odom.header.stamp.nanosec)
            if stamp <= previous:
                return
        self.odom = msg
        self.odom_arrival = time.monotonic()

    def initial_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if (msg.header.frame_id != 'map'
                or not all(math.isfinite(x) for x in (p.x, p.y, q.x, q.y, q.z, q.w))
                or abs(sum(x*x for x in (q.x, q.y, q.z, q.w))-1.) > .01):
            return
        self.initial_pose_ns = self.get_clock().now().nanoseconds
        self.initial_pose_matched = False
        self.map_tf_advanced = False
        self.last_published_stamp = None

    def slam_cb(self, msg):
        stamp_ns = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if (msg.header.frame_id == 'map' and self.initial_pose_ns is not None
                and stamp_ns > self.initial_pose_ns):
            self.initial_pose_matched = True

    def fusion_cb(self, msg):
        self.fusion_ok = bool(msg.data)
        self.fusion_arrival = time.monotonic()

    def scan_cb(self, msg):
        stamp_ns = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if not msg.header.frame_id or not msg.ranges:
            self.scan_arrival = None
            return
        if self.scan_stamp_ns is None or stamp_ns > self.scan_stamp_ns:
            self.scan_stamp_ns = stamp_ns
            self.scan_arrival = time.monotonic()

    def status(self, ready, reason):
        if not ready:
            self.get_logger().warning('LOCALIZATION BLOCKED: ' + reason, throttle_duration_sec=2.0)
        self.ready_pub.publish(Bool(data=ready))
        if reason != self.last_status:
            self.get_logger().info(reason)
            self.last_status = reason

    def tick(self):
        arrival = time.monotonic()
        if self.require_initial_pose and self.initial_pose_ns is None:
            self.status(False, 'Waiting for an initial map pose on /initialpose')
            return
        if (not self.fusion_ok or self.fusion_arrival is None
                or arrival-self.fusion_arrival > self.p['fusion_timeout']):
            self.status(False, 'Waiting for fresh fusion ready=true')
            return
        if (self.odom is None or self.odom_arrival is None
                or arrival-self.odom_arrival > self.p['odom_timeout']):
            self.status(False, 'Waiting for fresh EKF odometry')
            return
        if (self.scan_arrival is None or self.scan_stamp_ns is None
                or arrival-self.scan_arrival > self.p['scan_timeout']):
            self.status(False, 'Waiting for fresh LiDAR scans')
            return
        scan_age = (self.get_clock().now().nanoseconds-self.scan_stamp_ns)*1e-9
        if self.scan_stamp_ns <= 0 or scan_age < -0.05 or scan_age > self.p['scan_timeout']:
            self.status(False, 'LiDAR stamp is zero, stale or in the future')
            return
        if self.require_initial_pose and self.scan_stamp_ns <= self.initial_pose_ns:
            self.status(False, 'Waiting for a lidar scan newer than the origin pose')
            return
        stamp = self.odom.header.stamp
        stamp_ns = stamp.sec*1_000_000_000+stamp.nanosec
        age = (self.get_clock().now().nanoseconds-stamp_ns)*1e-9
        if stamp_ns <= 0 or age < -0.05 or age > self.p['odom_timeout']:
            self.status(False, 'EKF stamp is zero, stale or in the future')
            return
        try:
            # Latest common TF time avoids racing EKF odometry vs its TF publication.
            # Validate that time below, and preserve it instead of stamping stale TF as now.
            transform = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            self.status(False, 'Waiting for map -> base_link TF')
            return
        stamp = transform.header.stamp
        stamp_ns = stamp.sec*1_000_000_000+stamp.nanosec
        age = (self.get_clock().now().nanoseconds-stamp_ns)*1e-9
        tf_fresh = stamp_ns > 0 and -0.05 <= age <= self.p['odom_timeout']
        origin = self.initial_pose_ns
        # A stationary car does not make SLAM emit /pose. A scan after the origin is the liveness
        # proof; keep publishing that pose with the scan stamp until the map TF itself advances.
        startup_hold = self.require_initial_pose and not self.map_tf_advanced
        if tf_fresh and (origin is None or stamp_ns > origin or self.map_tf_advanced):
            if origin is not None and stamp_ns > origin:
                self.map_tf_advanced = True
            pose_ns = stamp_ns
        elif startup_hold and stamp_ns > 0 and age >= -0.05:
            pose_ns = self.scan_stamp_ns
        else:
            self.status(False, 'Map TF stamp is zero, stale or in the future')
            return
        t = transform.transform.translation
        q = transform.transform.rotation
        values = (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        norm = sum(v*v for v in (q.x, q.y, q.z, q.w))
        if not all(math.isfinite(v) for v in values) or abs(norm-1.) > 0.01:
            self.status(False, 'Invalid map pose transform')
            return
        if pose_ns != self.last_published_stamp:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp.sec = pose_ns//1_000_000_000
            pose.header.stamp.nanosec = pose_ns%1_000_000_000
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = t.x, t.y, t.z
            pose.pose.orientation = copy.deepcopy(q)
            self.pose_pub.publish(pose)
            self.last_published_stamp = pose_ns
        self.status(True, 'Map pose available; verify scan/map alignment before driving')


def main(args=None):
    rclpy.init(args=args)
    node = SlamPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
