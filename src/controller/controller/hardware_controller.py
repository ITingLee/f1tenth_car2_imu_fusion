from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
import time
from controller.hardware_mppi import HARDWARE_MPPI
import matplotlib.pyplot as plt
from rclpy.signals import SignalHandlerOptions

class ControllerNode(Node):
    def __init__(self):
        super().__init__('hardware_controller')
        self.declare_parameter('mode', 'reactive')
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
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.process_odom, 10)
        self.lidar_sub = self.create_subscription(LaserScan, '/scan', self.process_scan, 10)
        self.ctrl_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.reset_state_sub = self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.reset_pose, 10)
        self.timer_period = 0.05 # 20Hz timer for the controller
        self.timer = self.create_timer(self.timer_period, self.controller_execute)
        self.scan1 = False
        self.odom1 = False

    def publish_stop(self):
        msg = AckermannDriveStamped()
        msg.drive.steering_angle = 0.0
        msg.drive.speed = 0.0
        self.ctrl_pub.publish(msg)

    def process_scan(self, msg):
        if not self.scan1:
            self.get_logger().info('Saw a scan!')
            self.scan1 = True
        self.mppi_ctrl.save_scan(msg)
        
    def reset_pose(self, msg):
        r = R.from_quat([msg.pose.pose.orientation.x,
                        msg.pose.pose.orientation.y,
                        msg.pose.pose.orientation.z,
                        msg.pose.pose.orientation.w])
        rpy = r.as_euler('xyz', degrees=False)
        x = msg.pose.pose.point.x
        y = msg.pose.pose.point.y
        self.mppi_ctrl.reset_pose([x, y, rpy[2]])


    def process_odom(self, msg):
        if not self.odom1:
            self.get_logger().info('Saw an odom!')
            self.odom1 = True
        self.mppi_ctrl.set_odom(msg)
        
    def controller_execute(self):
        (v, delta) = self.mppi_ctrl.execute()
        msg = AckermannDriveStamped()
        msg.drive.steering_angle = delta
        msg.drive.speed = v
        self.ctrl_pub.publish(msg)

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
        plot_path = '/home/orin/car2_ws/hardware_controller_log.png'
        csv_path = '/home/orin/car2_ws/hardware_controller_log.csv'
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
            plt.show()
        except Exception as exc:
            self.get_logger().info(f'Plot window unavailable: {exc}')



def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.publish_stop()
        node.print_results()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()