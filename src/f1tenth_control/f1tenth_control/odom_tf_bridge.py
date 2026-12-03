#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


def quat_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class OdomTFBridge(Node):
    def __init__(self):
        super().__init__('odom_tf_bridge')
        self.declare_parameter('lidar_x_offset', 0.27)
        lidar_x = self.get_parameter('lidar_x_offset').value

        self.br = TransformBroadcaster(self)
        self.static_br = StaticTransformBroadcaster(self)

        # 發佈車體中心到 Hokuyo 光達的靜態 TF
        st = TransformStamped()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = 'base_link'
        st.child_frame_id = 'laser'
        st.transform.translation.x = float(lidar_x)
        st.transform.translation.y = 0.0
        st.transform.translation.z = 0.0
        st.transform.rotation.w = 1.0
        self.static_br.sendTransform(st)

        # IMU 融合與自動偵測狀態
        self.imu_sub = None
        self.imu_topic_name = None
        self.imu_ready = False
        self.imu_yaw = 0.0
        self.imu_init_yaw = None
        self.last_imu_t = None
        self.gyro_bias_samples = []
        self.gyro_bias = 0.0

        # 里程計積分位置
        self.x = 0.0
        self.y = 0.0
        self.last_odom_x = None
        self.last_odom_y = None

        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(Odometry, '/odom', self.odom_cb, qos)
        self.scan_timer = self.create_timer(0.5, self.discover_imu_topic)
        self.get_logger().info(
            f'OdomTFBridge started: odom -> base_link -> laser (x={lidar_x}), scanning for IMU...'
        )

    def discover_imu_topic(self):
        if self.imu_sub is not None:
            return
        priority = ['/sensors/imu/raw', '/imu', '/imu/data', '/vesc/sensors/imu/raw']
        available = dict(self.get_topic_names_and_types())
        imu_candidates = [
            t for t, types in available.items()
            if 'sensor_msgs/msg/Imu' in types
        ]
        if not imu_candidates:
            return

        chosen = next((p for p in priority if p in imu_candidates), imu_candidates[0])
        self.imu_topic_name = chosen
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.imu_sub = self.create_subscription(Imu, chosen, self.imu_cb, qos)
        self.get_logger().info(
            f'Auto-detected IMU topic: {chosen}. Keep vehicle still for 2s to calibrate...'
        )

    def imu_cb(self, msg: Imu):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        has_quat = abs(msg.orientation.w) > 1e-3 or abs(msg.orientation.z) > 1e-3

        if has_quat:
            raw_yaw = quat_to_yaw(msg.orientation)
            if self.imu_init_yaw is None:
                self.imu_init_yaw = raw_yaw
                self.imu_ready = True
                self.get_logger().info(f'[{self.imu_topic_name}] Quaternion locked! IMU+Odom TF fusion active.')
            diff = raw_yaw - self.imu_init_yaw
            self.imu_yaw = math.atan2(math.sin(diff), math.cos(diff))
        else:
            gz = msg.angular_velocity.z
            if not self.imu_ready:
                self.gyro_bias_samples.append(gz)
                if len(self.gyro_bias_samples) >= 80:
                    self.gyro_bias = sum(self.gyro_bias_samples) / len(self.gyro_bias_samples)
                    self.imu_ready = True
                    self.last_imu_t = t
                    self.get_logger().info(
                        f'[{self.imu_topic_name}] Gyro calibrated (bias={self.gyro_bias:.5f})! IMU+Odom TF fusion active.'
                    )
                return
            dt = t - self.last_imu_t
            self.last_imu_t = t
            if 0.0 < dt < 0.2:
                self.imu_yaw += (gz - self.gyro_bias) * dt

    def odom_cb(self, msg: Odometry):
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        odom_yaw = quat_to_yaw(msg.pose.pose.orientation)

        if self.last_odom_x is None:
            self.last_odom_x = ox
            self.last_odom_y = oy
            return

        dx = ox - self.last_odom_x
        dy = oy - self.last_odom_y
        ds = math.hypot(dx, dy)
        forward = (dx * math.cos(odom_yaw) + dy * math.sin(odom_yaw)) >= 0.0
        if not forward:
            ds = -ds

        self.last_odom_x = ox
        self.last_odom_y = oy

        # IMU 就緒時用高抗打滑 IMU Yaw；未偵測到時自動退回純 /odom
        active_yaw = self.imu_yaw if self.imu_ready else odom_yaw
        self.x += ds * math.cos(active_yaw)
        self.y += ds * math.sin(active_yaw)

        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        qx, qy, qz, qw = yaw_to_quat(active_yaw)
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.br.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTFBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()