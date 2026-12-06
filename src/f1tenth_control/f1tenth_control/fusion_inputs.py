#!/usr/bin/env python3
"""Validate wheel/IMU data and calibrate gyro before robot_localization EKF.

No orientation or acceleration estimate is invented. Mounting TF is required.
"""
import copy
import math
import time
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener, TransformException


def rotation_matrix(q):
    a = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = np.linalg.norm(a)
    if not np.all(np.isfinite(a)) or norm < 1e-6:
        raise ValueError('Invalid mounting quaternion')
    x, y, z, w = a / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def gyro_to_si(velocity, covariance, units):
    """Convert explicit input units; angular covariance scales by scale squared."""
    scales = {'rad_s': 1.0, 'deg_s': math.pi / 180.0}
    if units not in scales:
        raise ValueError('gyro_units must be rad_s or deg_s')
    scale = scales[units]
    return np.asarray(velocity, dtype=float)*scale, np.asarray(covariance, dtype=float)*scale*scale


class GyroCalibration:
    def __init__(self, duration=2.0, min_samples=40):
        self.duration = duration
        self.min_samples = min_samples
        self.samples = []
        self.bias = None
        self.variance = 0.0

    def add(self, stamp, rate, stationary):
        if self.bias is not None:
            return True
        if not stationary or abs(rate) > 0.15:
            self.samples.clear()
            return False
        if self.samples and (stamp <= self.samples[-1][0] or stamp-self.samples[-1][0] > 0.3):
            self.samples.clear()
        self.samples.append((stamp, rate))
        # Keep calibration storage bounded even for unusually fast streams.
        if len(self.samples) > 5000:
            self.samples = self.samples[::2]
        if len(self.samples) < self.min_samples or stamp-self.samples[0][0] < self.duration:
            return False
        rates = np.array([s[1] for s in self.samples])
        if np.std(rates) > 0.02:
            self.samples.clear()
            return False
        self.bias = float(np.mean(rates))
        self.variance = float(np.var(rates))
        return True


class FusionInputs(Node):
    def __init__(self):
        super().__init__('fusion_inputs')
        defaults = dict(imu_topic='', odom_topic='/odom', base_frame='base_link',
                        imu_frame_override='', gyro_units='rad_s', wheel_vx_sign=1.0,
                        sensor_timeout=0.3, stamp_tolerance=0.3,
                        gyro_variance_floor=0.0025, wheel_variance_floor=0.04)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.p = {key: self.get_parameter(key).value for key in defaults}
        if not self.p['imu_topic']:
            raise ValueError('Set imu_topic to the verified car2 sensor_msgs/msg/Imu topic')
        for key in ('sensor_timeout', 'stamp_tolerance', 'gyro_variance_floor', 'wheel_variance_floor'):
            if not math.isfinite(self.p[key]) or self.p[key] <= 0:
                raise ValueError(f'{key} must be positive and finite')
        if self.p['gyro_units'] not in ('rad_s', 'deg_s'):
            raise ValueError('gyro_units must be rad_s or deg_s')
        if self.p['wheel_vx_sign'] not in (-1.0, 1.0):
            raise ValueError('wheel_vx_sign must be +1.0 or -1.0')
        self.imu_frame_seen = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.cal = GyroCalibration()
        self.last_stamp = {}
        self.last_arrival = {}
        self.velocity = math.inf
        self.odom_rate = math.inf
        self.ready = False
        self.fault_latched = False
        self.filter_arrival = None
        self.imu_pub = self.create_publisher(Imu, '/fusion/imu', 5)
        self.odom_pub = self.create_publisher(Odometry, '/fusion/wheel_odom', 5)
        self.ready_pub = self.create_publisher(Bool, '/fusion/ready', 1)
        self.create_subscription(Odometry, self.p['odom_topic'], self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(Imu, self.p['imu_topic'], self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self.filtered_cb, qos_profile_sensor_data)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.health, clock=self.steady)
        self.get_logger().info(f'IMU input units={self.p["gyro_units"]}; blank-frame override={self.p["imu_frame_override"] or "unset"}')
        self.get_logger().info(f'Wheel vx sign entering EKF={self.p["wheel_vx_sign"]:+.0f}; raw odom and motor commands unchanged.')
        if self.p['imu_frame_override'] == self.p['base_frame']:
            self.get_logger().warning('Blank IMU frame uses a planar body-axis assumption. Verify body CCW produces positive fused z; this does not verify mounting roll/pitch.')
        self.get_logger().info('Hold car completely still for >=2 seconds; waiting for wheel odom + mounting TF + gyro.')

    def warn(self, reason):
        self.get_logger().warning(reason, throttle_duration_sec=2.0)

    def stamp_valid(self, msg, key):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        now = self.get_clock().now().nanoseconds*1e-9
        if t <= 0 or abs(now-t) > self.p['stamp_tolerance'] or t <= self.last_stamp.get(key, -1):
            self.warn(f'{key}: stale, future, zero or out-of-order timestamp; check clocks.')
            return None
        return t

    def accept(self, key, stamp):
        self.last_stamp[key] = stamp
        self.last_arrival[key] = time.monotonic()

    def fresh(self, key):
        return time.monotonic()-self.last_arrival.get(key, -math.inf) < self.p['sensor_timeout']

    def odom_cb(self, msg):
        t = self.stamp_valid(msg, 'odom')
        v = msg.twist.twist.linear
        wz = msg.twist.twist.angular.z
        if t is None:
            return
        if msg.child_frame_id != self.p['base_frame'] or not np.all(np.isfinite([v.x, v.y, wz])):
            self.warn('Wheel odom must have finite body velocity and child_frame_id=base_frame.')
            return
        cov = np.asarray(msg.twist.covariance).reshape(6, 6)
        if not np.all(np.isfinite(cov)) or cov[0, 0] < 0:
            self.warn('Invalid wheel twist covariance.')
            return
        self.accept('odom', t)
        self.velocity = math.hypot(v.x, v.y)
        self.odom_rate = abs(wz)
        out = copy.deepcopy(msg)
        sign = self.p['wheel_vx_sign']
        out.twist.twist.linear.x *= sign
        # D C D^T with D=diag(sign,1,1,1,1,1). Only vx is consumed by EKF.
        for j in range(1, 6):
            out.twist.covariance[j] *= sign
            out.twist.covariance[6*j] *= sign
        # Only vx is fused. Do not treat unprovided covariance as near-perfect vx.
        out.twist.covariance[0] = max(float(cov[0, 0]), self.p['wheel_variance_floor'])
        self.odom_pub.publish(out)

    def imu_cb(self, msg):
        t = self.stamp_valid(msg, 'imu')
        if t is None:
            return
        frame = msg.header.frame_id or self.p['imu_frame_override']
        if not frame or msg.angular_velocity_covariance[0] < 0:
            self.warn('IMU needs angular velocity and frame_id. For a blank header only, set imu_frame_override to the VERIFIED mounting frame.')
            return
        if self.imu_frame_seen is not None and frame != self.imu_frame_seen:
            self.warn('IMU frame changed. Rejecting data; restart fusion after checking the sensor.')
            return
        g = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        cov = np.array(msg.angular_velocity_covariance).reshape(3, 3)
        if not np.all(np.isfinite(g)) or not np.all(np.isfinite(cov)):
            self.warn('Invalid gyro/covariance.')
            return
        g, cov = gyro_to_si(g, cov, self.p['gyro_units'])
        if np.all(cov == 0):
            cov = np.eye(3)*self.p['gyro_variance_floor']
        if not np.allclose(cov, cov.T) or np.min(np.linalg.eigvalsh(cov)) < -1e-9:
            self.warn('Gyro covariance must be symmetric positive semidefinite.')
            return
        try:
            # IMU mounting is rigid. Latest TF avoids extrapolation on static mount chains.
            if frame == self.p['base_frame']:
                rot = np.eye(3)
            else:
                mount = self.tf.lookup_transform(self.p['base_frame'], frame, Time())
                rot = rotation_matrix(mount.transform.rotation)
        except (TransformException, ValueError) as exc:
            self.warn(f'Missing/invalid IMU mounting TF: {exc}')
            return
        self.imu_frame_seen = frame
        g = rot @ g
        cov = rot @ cov @ rot.T
        stationary = self.fresh('odom') and self.velocity < 0.02 and self.odom_rate < 0.03
        self.accept('imu', t)
        had_bias = self.cal.bias is not None
        if not self.cal.add(t, float(g[2]), stationary):
            return
        if not had_bias:
            self.get_logger().info(f'Gyro calibration complete: body z bias={self.cal.bias:.6f} rad/s')
        out = Imu()
        out.header = copy.deepcopy(msg.header)
        out.header.frame_id = self.p['base_frame']
        out.orientation_covariance[0] = -1.0
        out.linear_acceleration_covariance[0] = -1.0
        # Planar EKF consumes only z angular velocity, with its original measurement stamp.
        out.angular_velocity.z = float(g[2]-self.cal.bias)
        variance = max(float(cov[2, 2]), self.p['gyro_variance_floor'], self.cal.variance)
        out.angular_velocity_covariance = [variance, 0., 0., 0., variance, 0., 0., 0., variance]
        self.imu_pub.publish(out)

    def filtered_cb(self, msg):
        t = self.stamp_valid(msg, 'filtered')
        q = msg.pose.pose.orientation
        values = [msg.pose.pose.position.x, msg.pose.pose.position.y, q.x, q.y, q.z, q.w]
        if (t is not None and msg.header.frame_id == 'odom'
                and msg.child_frame_id == self.p['base_frame'] and np.all(np.isfinite(values))
                and abs(sum(v*v for v in values[2:])-1.0) < 0.01):
            self.last_stamp['filtered'] = t
            self.filter_arrival = time.monotonic()

    def health(self):
        inputs_ok = self.cal.bias is not None and self.fresh('imu') and self.fresh('odom')
        filter_ok = self.filter_arrival is not None and time.monotonic()-self.filter_arrival < self.p['sensor_timeout']
        if self.ready and not (inputs_ok and filter_ok):
            self.fault_latched = True
            self.warn('Fusion lost data after becoming ready. Stop; restart fusion + SLAM before continuing.')
        self.ready = inputs_ok and filter_ok and not self.fault_latched
        self.ready_pub.publish(Bool(data=self.ready))


def main(args=None):
    rclpy.init(args=args)
    node = FusionInputs()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
