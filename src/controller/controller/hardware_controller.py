from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from std_msgs.msg import Bool
from pathlib import Path
from datetime import datetime
from rclpy.executors import ExternalShutdownException
import time
from controller.hardware_mppi import HARDWARE_MPPI
import matplotlib.pyplot as plt
from rclpy.signals import SignalHandlerOptions

class ControllerNode(Node):
    def __init__(self):
        super().__init__('hardware_controller')
        self.declare_parameter('mode', 'reactive')
        self.declare_parameter('log_directory', str(Path.home()/'mppi_logs'))
        self.declare_parameter('show_plots', False)
        self.received = {}
        self.stamps = {}
        self.health = {'fusion': False, 'localization': False}
        self.reset_stamp = 0
        self.timeouts = {'scan': 0.3, 'state': 0.3, 'fusion': 0.5, 'localization': 0.5}
        self.log_directory = Path(self.get_parameter('log_directory').value).expanduser() / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.show_plots = bool(self.get_parameter('show_plots').value)
        self.declare_parameter('waypoint_file', '')
        self.declare_parameter('cte_weight', 10.0)
        self.declare_parameter('track_progress_weight', 2.0)
        mode = self.get_parameter('mode').value
        waypoint_file = self.get_parameter('waypoint_file').value
        self.mppi_ctrl = HARDWARE_MPPI(
            mode=mode,
            waypoint_file=waypoint_file,
            cte_weight=float(self.get_parameter('cte_weight').value),
            track_progress_weight=float(self.get_parameter('track_progress_weight').value),
        )
        if self.mppi_ctrl.mode == 'waypoint':
            self.get_logger().info(
                f"Waypoint tracking: {self.mppi_ctrl.waypoint_count} points, "
                f"{self.mppi_ctrl.track_length:.2f} m, file {self.mppi_ctrl.waypoint_file}"
            )
        else:
            self.get_logger().info('Hardware MPPI mode: reactive')
        # Only the map pose can be compared with the map-frame centerline CSV.
        if self.mppi_ctrl.mode == 'waypoint':
            self.pose_sub = self.create_subscription(PoseStamped, '/localization/pose', self.process_pose, 10)
            self.ready_sub = self.create_subscription(Bool, '/localization/ready', self.localization_ready, 1)
        else:
            self.odom_sub = self.create_subscription(Odometry, '/odom', self.process_odom, 10)
        # Preserve the previously working LiDAR QoS, per the hardware operator.
        self.lidar_sub = self.create_subscription(LaserScan, '/scan', self.process_scan, 10)
        self.fusion_sub = self.create_subscription(Bool, '/fusion/ready', self.fusion_ready, 1)
        self.ctrl_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.reset_state_sub = self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.reset_pose, 10)
        self.timer = self.create_timer(0.05, self.controller_execute)

    def publish_stop(self):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.drive.steering_angle = 0.0
        msg.drive.speed = 0.0
        self.ctrl_pub.publish(msg)

    def accept_stamp(self, key, header):
        stamp = header.stamp.sec*1_000_000_000+header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds-stamp)*1e-9
        if (stamp <= 0 or age < -0.05 or age > self.timeouts[key]
                or stamp <= self.stamps.get(key, 0)):
            self.received.pop(key, None)
            return False
        self.stamps[key] = stamp
        self.received[key] = time.monotonic()
        return True

    def fusion_ready(self, msg):
        self.health['fusion'] = bool(msg.data)
        self.received['fusion'] = time.monotonic()
        if not msg.data:
            self.publish_stop()

    def localization_ready(self, msg):
        self.health['localization'] = bool(msg.data)
        self.received['localization'] = time.monotonic()
        if not msg.data:
            self.publish_stop()

    def process_scan(self, msg):
        ranges = np.asarray(msg.ranges)
        meta = (msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
        valid = (ranges.size > 0 and msg.header.frame_id
                 and np.all(np.isfinite(meta)) and msg.angle_increment > 0
                 and 0 <= msg.range_min < msg.range_max
                 and np.any(np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges > 0)
                            & (ranges <= msg.range_max)))
        if not valid or not self.accept_stamp('scan', msg.header):
            self.received.pop('scan', None)
            self.publish_stop()
            return
        self.mppi_ctrl.save_scan(msg)

    def set_state(self, pose):
        p, q = pose.position, pose.orientation
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if not np.all(np.isfinite(values)) or abs(sum(x*x for x in values[3:])-1.) > .01:
            self.received.pop('state', None)
            self.publish_stop()
            return
        yaw = R.from_quat(values[3:]).as_euler('xyz', degrees=False)[2]
        self.mppi_ctrl.reset_state([p.x, p.y, yaw])

    def process_pose(self, msg):
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if (msg.header.frame_id != 'map' or stamp <= self.reset_stamp
                or not self.accept_stamp('state', msg.header)):
            self.received.pop('state', None)
            self.publish_stop()
            return
        self.set_state(msg.pose)

    def process_odom(self, msg):
        if (msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link'
                or not self.accept_stamp('state', msg.header)):
            self.received.pop('state', None)
            self.publish_stop()
            return
        self.set_state(msg.pose.pose)

    def reset_pose(self, msg):
        if self.mppi_ctrl.mode == 'waypoint':
            # RViz's initial guess belongs to SLAM. Do not drive from that guess;
            # wait for a subsequent map pose and fresh localization-ready message.
            self.reset_stamp = self.get_clock().now().nanoseconds
            self.received.pop('state', None)
            self.health['localization'] = False
            self.publish_stop()
        # Reactive mode stays in odom coordinates; map initialpose must not overwrite it.

    def data_available(self):
        now = time.monotonic()
        required = ['scan', 'state', 'fusion']
        if self.mppi_ctrl.mode == 'waypoint':
            required.append('localization')
        for key in required:
            if now-self.received.get(key, -float('inf')) > self.timeouts[key]:
                return False
            if key in self.health and not self.health[key]:
                return False
            if key in ('scan', 'state'):
                age = (self.get_clock().now().nanoseconds-self.stamps.get(key, 0))*1e-9
                if age < -0.05 or age > self.timeouts[key]:
                    return False
        return True

    def controller_execute(self):
        if not self.data_available():
            self.publish_stop()
            return
        try:
            v, delta = self.mppi_ctrl.execute()
            if (not self.data_available() or not np.all(np.isfinite([v, delta]))
                    or not 0 <= v <= self.mppi_ctrl.v_lim+1e-6
                    or abs(delta) > self.mppi_ctrl.delta_lim+1e-6):
                self.publish_stop()
                return
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.drive.steering_angle = float(delta)
            msg.drive.speed = float(v)
            self.ctrl_pub.publish(msg)
        except Exception:
            self.publish_stop()
            raise

    def print_results(self):
        controls = self.mppi_ctrl.logging
        if not controls:
            return
        v, delta, ess, lat_cost, progress_cost, heading_cost, lidar_cost, _, gap_alpha, cte_m, s_m, t = zip(*controls)
        t = [t_i- t[0] for t_i in t]
        fig, ((ax1, ax2), (ax3, ax4), (ax5, ax6), (ax7, ax8)) = plt.subplots(4, 2, sharex=True)
        # Top graph: X vs. Time
        ax1.plot(t, v, marker='o', color='tab:blue')
        ax1.set_title('V over Time')
        ax1.set_ylabel('V')
        ax1.grid(True)

        # Bottom graph: Y over Time
        ax2.plot(t, delta, marker='s', color='tab:orange')
        ax2.set_title('Steering Angle over Time')
        ax2.set_xlabel('Time')
        ax2.set_ylabel('Steering Angle')
        ax2.grid(True)

        # Bottom graph: ESS over Time
        ax3.plot(t, ess, marker='s', color='tab:pink')
        ax3.set_title('ESS over Time')
        ax3.set_xlabel('Time')
        ax3.set_ylabel('ESS')
        ax3.grid(True)

        # Bottom graph: Y over Time
        ax4.plot(t, lat_cost, marker='s', color='tab:green')
        ax4.set_title('Lat Cost over Time')
        ax4.set_xlabel('Time')
        ax4.set_ylabel('Lat Cost')
        ax4.grid(True)
        # Bottom graph: Y over Time
        ax5.plot(t, progress_cost, marker='s', color='tab:red')
        ax5.set_title('Track progress cost' if self.mppi_ctrl.mode == 'waypoint' else 'Progress Cost over Time')
        ax5.set_xlabel('Time')
        ax5.set_ylabel('Progress Cost')
        ax5.grid(True)
        # Bottom graph: Heading Cost over Time
        ax6.plot(t, heading_cost, marker='s', color='tab:purple')
        ax6.set_title('Heading Cost over Time')
        ax6.set_xlabel('Time')
        ax6.set_ylabel('Heading Cost')
        ax6.grid(True)
        # Bottom graph: Lidar Cost over Time
        ax7.plot(t, lidar_cost, marker='s', color='tab:brown')
        ax7.set_title('Lidar Cost over Time')
        ax7.set_xlabel('Time')
        ax7.set_ylabel('Lidar Cost')
        ax7.grid(True)
        if self.mppi_ctrl.mode == 'waypoint':
            ax8.plot(t, cte_m, marker='s', color='tab:gray')
            ax8.set_title('Crosstrack error')
            ax8.set_ylabel('m')
        else:
            ax8.plot(t, gap_alpha, marker='s', color='tab:gray')
            ax8.set_title('Gap heading offset')
            ax8.set_ylabel('rad')
        ax8.set_xlabel('Time')
        ax8.grid(True)

        plt.tight_layout()
        self.log_directory.mkdir(parents=True, exist_ok=True)
        plot_path = self.log_directory/'hardware_controller_log.png'
        csv_path = self.log_directory/'hardware_controller_log.csv'
        fig.savefig(plot_path)
        np.savetxt(
            csv_path,
            np.asarray(controls, dtype=np.float64),
            delimiter=',',
            header='v,delta,ess,lat_cost,progress_cost,heading_cost,lidar_cost,clearance_heading,gap_alpha,cte_m,s_m,t',
            comments='',
        )
        if self.mppi_ctrl.mode == 'waypoint':
            self.get_logger().info(
                f'Final crosstrack {cte_m[-1]:.3f} m at arc {s_m[-1]:.2f} m'
            )
        self.get_logger().info(f'Saved {plot_path} and {csv_path}')
        try:
            if self.show_plots:
                plt.show()
            else:
                plt.close(fig)
        except Exception as exc:
            self.get_logger().info(f'Plot window unavailable: {exc}')



def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = ControllerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                if rclpy.ok():
                    node.publish_stop()
            finally:
                try:
                    node.print_results()
                except Exception as exc:
                    node.get_logger().error(f'Could not save MPPI logs: {exc}')
                finally:
                    node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
