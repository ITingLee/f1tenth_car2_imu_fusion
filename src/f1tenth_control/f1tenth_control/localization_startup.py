"""Bring up saved-map localization after the EKF transform covers the lidar."""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

# RViz's 2D Pose Estimate uses this yaw variance, (pi/12)^2.
_RVIZ_YAW_VARIANCE = 0.06853891909122467


def startup_pose(x, y, yaw):
    """Map-frame pose. Yaw is radians about Z."""
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        raise ValueError('initial pose must be finite x, y, yaw')
    half = 0.5 * yaw
    return {'frame': 'map', 'x': float(x), 'y': float(y), 'z': 0.0,
            'qx': 0.0, 'qy': 0.0, 'qz': math.sin(half), 'qw': math.cos(half)}


def valid_initial_pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return (msg.header.frame_id == 'map'
            and all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.) <= .01)


def gate_open(fusion_ok, fusion_age, tf_ok, fusion_timeout):
    return (bool(fusion_ok) and fusion_age is not None and 0.0 <= fusion_age <= fusion_timeout
            and bool(tf_ok))


def note_stable(since, now, duration, gate):
    """Track how long the gate has stayed open. A drop starts the wait over."""
    if not gate:
        return False, None
    if since is None:
        return False, now
    return (now - since) >= duration, since


def scan_tf_usable(age, history_ok, max_age=0.2):
    """The newest odom->laser sample can cover a scan.

    SLAM needs one lidar period of history behind that sample. Comparing against
    the computer clock instead fails whenever the EKF stamp is older than one
    scan, which a 20 Hz filter normally is. max_age matches SLAM's transform timeout.
    """
    return bool(history_ok) and age is not None and -0.05 <= age <= max_age


def wait_reason(fusion_ok, fusion_age, tf_ok, fusion_timeout):
    if not gate_open(fusion_ok, fusion_age, True, fusion_timeout):
        return 'Waiting for fusion ready and a fresh EKF pose. Hold the car still for gyro calibration.'
    if not tf_ok:
        return 'Waiting until the odom to laser transform covers a full lidar period.'
    return ''


def transition_for(state_id):
    """Lifecycle transition that moves SLAM one step toward active, or None when it is active.

    State ids are lifecycle_msgs primary states: 1 unconfigured, 2 inactive, 3 active.
    Transition ids: 1 configure, 3 activate.
    """
    if state_id == 1:
        return 1
    if state_id == 2:
        return 3
    if state_id == 3:
        return None
    return state_id


class LocalizationStartup(Node):
    def __init__(self):
        super().__init__('localization_startup')
        for name, default in (('initial_x', 0.0), ('initial_y', 0.0), ('initial_yaw', 0.0),
                              ('scan_period', 0.05), ('stable_time', 1.0), ('fusion_timeout', 0.5)):
            self.declare_parameter(name, default)
        self.declare_parameter('auto_initial_pose', True)
        self.auto_initial_pose = bool(self.get_parameter('auto_initial_pose').value)
        self.pose = startup_pose(*(float(self.get_parameter(name).value)
                                  for name in ('initial_x', 'initial_y', 'initial_yaw')))
        self.scan_period = float(self.get_parameter('scan_period').value)
        self.stable_time = float(self.get_parameter('stable_time').value)
        self.fusion_timeout = float(self.get_parameter('fusion_timeout').value)
        if min(self.scan_period, self.stable_time, self.fusion_timeout) <= 0:
            raise ValueError('scan_period, stable_time, and fusion_timeout must be positive')
        self.fusion_ok = False
        self.fusion_arrival = None
        self.stable_since = None
        self.stage = 'fusion'
        self.pending = None
        self.pose_sent = False
        self.announced = False
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(Bool, '/fusion/ready', self.fusion_cb, 1)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.initial_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.initial_cb, 1)
        self.create_subscription(PoseStamped, '/localization/pose', self.pose_cb, 10)
        self.get_state = self.create_client(GetState, '/slam_toolbox/get_state')
        self.change_state = self.create_client(ChangeState, '/slam_toolbox/change_state')
        self.create_timer(0.1, self.tick)
        action = (f'publish the initial map pose ({self.pose["x"]:.2f}, {self.pose["y"]:.2f}, '
                  f'yaw {float(self.get_parameter("initial_yaw").value):.2f} rad) once'
                  if self.auto_initial_pose else 'wait for RViz 2D Pose Estimate on /initialpose')
        self.get_logger().info(
            'Hold the car still. SLAM stays inactive until the EKF covers the lidar, '
            f'then configure/activate SLAM and {action}.')

    def fusion_cb(self, msg):
        self.fusion_ok = bool(msg.data)
        self.fusion_arrival = time.monotonic()

    def initial_cb(self, msg):
        if self.auto_initial_pose:
            return
        if not valid_initial_pose(msg):
            self.get_logger().warning('Ignoring invalid /initialpose; use a finite map-frame pose.')
            return
        if self.stage not in ('wait_initial', 'done'):
            self.get_logger().warning(
                'SLAM is not ready for the initial pose yet. Wait for the RViz prompt and try again.',
                throttle_duration_sec=2.0)
            return
        self.pose_sent = True
        self.announced = False
        self.stage = 'done'
        self.get_logger().info('Manual initial pose received. Wait for map pose and verify scan/map alignment.')

    def pose_cb(self, msg):
        if self.pose_sent and not self.announced and msg.header.frame_id == 'map':
            self.announced = True
            self.get_logger().info('Map pose is publishing. Start the MPPI controller.')

    def steady(self):
        return time.monotonic()

    def fusion_age(self):
        if self.fusion_arrival is None:
            return None
        return self.steady() - self.fusion_arrival

    def transform_covers_scan(self):
        try:
            latest = self.tf.lookup_transform('odom', 'laser', Time())
        except TransformException:
            return False
        stamp_ns = latest.header.stamp.sec*1_000_000_000 + latest.header.stamp.nanosec
        if stamp_ns <= 0:
            return False
        age = (self.get_clock().now().nanoseconds - stamp_ns)*1e-9
        past = Time(nanoseconds=stamp_ns) - Duration(seconds=self.scan_period)
        try:
            self.tf.lookup_transform('odom', 'laser', past)
            history = True
        except TransformException:
            history = False
        return scan_tf_usable(age, history)

    def tick(self):
        if self.stage in ('done', 'wait_initial'):
            return
        if self.stage == 'fusion':
            self._wait_for_ekf('bringup', 'EKF transform covers the lidar. Configuring SLAM.')
            return
        if self.stage == 'recover':
            self._wait_for_ekf('publish', 'EKF recovered after the pose-graph load.')
            return
        if self.stage == 'publish':
            self._finish_startup()
            return
        self._advance_slam()

    def _wait_for_ekf(self, nxt, done_message):
        age = self.fusion_age()
        tf_ok = self.transform_covers_scan()
        open_gate = gate_open(self.fusion_ok, age, tf_ok, self.fusion_timeout)
        ready, self.stable_since = note_stable(self.stable_since, self.steady(), self.stable_time, open_gate)
        if ready:
            self.stage = nxt
            self.stable_since = None
            self.get_logger().info(done_message)
            if nxt == 'publish':
                self._finish_startup()
            return
        reason = wait_reason(self.fusion_ok, age, tf_ok, self.fusion_timeout)
        if reason:
            self.get_logger().info(reason, throttle_duration_sec=5.0)

    def _advance_slam(self):
        if self.pending is not None:
            if not self.pending.done():
                return
            result = self.pending.result()
            kind = self.pending_kind
            self.pending = None
            if kind == 'get':
                self._request_transition(result.current_state.id)
            elif result.success:
                self._request_state()
            else:
                self.get_logger().error('SLAM lifecycle change failed. Retrying.')
                self._request_state()
            return
        if not self.get_state.service_is_ready() or not self.change_state.service_is_ready():
            self.get_logger().info('Waiting for the SLAM lifecycle services.', throttle_duration_sec=5.0)
            return
        self._request_state()

    def _request_state(self):
        self.pending_kind = 'get'
        self.pending = self.get_state.call_async(GetState.Request())

    def _request_transition(self, state_id):
        transition = transition_for(state_id)
        if transition is None:
            self.stage = 'recover'
            self.stable_since = None
            self.get_logger().info('SLAM is active. Waiting for the EKF to settle before initial positioning.')
            return
        if transition not in (1, 3):
            self.get_logger().error(
                f'SLAM lifecycle state {state_id} cannot be started. Retrying.',
                throttle_duration_sec=5.0)
            return
        request = ChangeState.Request()
        request.transition.id = transition
        self.pending_kind = 'change'
        self.pending = self.change_state.call_async(request)
        name = 'configure' if transition == 1 else 'activate'
        self.get_logger().info(f'SLAM {name} requested.')

    def _finish_startup(self):
        if not self.auto_initial_pose:
            self.stage = 'wait_initial'
            self.get_logger().info('SLAM is ready. Set the initial position and heading with RViz 2D Pose Estimate.')
            return
        self._publish_origin()

    def _publish_origin(self):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.pose['frame']
        msg.pose.pose.position.x = self.pose['x']
        msg.pose.pose.position.y = self.pose['y']
        msg.pose.pose.orientation.z = self.pose['qz']
        msg.pose.pose.orientation.w = self.pose['qw']
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = _RVIZ_YAW_VARIANCE
        self.pose_pub.publish(msg)
        self.pose_sent = True
        self.stage = 'done'
        yaw = float(self.get_parameter('initial_yaw').value)
        self.get_logger().info(
            f'Published /initialpose at ({self.pose["x"]:.2f}, {self.pose["y"]:.2f}), yaw {yaw:.2f} rad. '
            'Start MPPI after the map pose is publishing and scan/map alignment is verified.')


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationStartup()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
