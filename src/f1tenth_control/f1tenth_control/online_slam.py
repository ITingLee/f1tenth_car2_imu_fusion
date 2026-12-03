#!/usr/bin/env python3
"""Map a track using timestamped odometry and local LiDAR scan matching."""

from collections import deque
import csv
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
from PIL import Image
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
import yaml


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def rotate(xy, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array(((c, -s), (s, c))) @ xy


def occupied_likelihood(occupied):
    """Give endpoints partial credit within one or two cells of a wall."""
    height, width = occupied.shape
    padded = np.pad(occupied, 2)
    likelihood = occupied.astype(np.float32)
    for dy in range(-2, 3):
        for dx in range(-2, 3):
            distance_sq = dx * dx + dy * dy
            if distance_sq == 0 or distance_sq > 4:
                continue
            nearby = padded[2 + dy:2 + dy + height, 2 + dx:2 + dx + width]
            np.maximum(likelihood, nearby * np.exp(-0.5 * distance_sq), out=likelihood)
    return likelihood


def centerline_in_free_space(csv_path, grid, origin, resolution):
    """Check the sampled CSV polyline against the original occupancy grid."""
    with csv_path.open(newline='') as stream:
        rows = list(csv.reader(stream))
    if len(rows) < 4 or any(len(row) != 4 for row in rows):
        return False
    try:
        data = np.asarray(rows, dtype=float)
    except ValueError:
        return False
    xy = data[:, :2]
    if not np.isfinite(data).all() or not np.allclose(xy[0], xy[-1], atol=0.001, rtol=0):
        return False
    twice_area = abs(np.sum(xy[:-1, 0] * xy[1:, 1] - xy[:-1, 1] * xy[1:, 0]))
    if twice_area <= 2 * resolution**2:
        return False
    height, width = grid.shape
    cells = (xy - origin) / resolution
    if np.any(cells < 0) or np.any(cells >= [width, height]):
        return False
    for start, end in zip(cells[:-1], cells[1:]):
        count = max(2, int(np.ceil(4 * np.linalg.norm(end - start))) + 1)
        ix, iy = np.floor(np.linspace(start, end, count)).astype(int).T
        if np.any(grid[iy, ix] != 0):
            return False
    return True


class ScanMatchingSLAM(Node):
    def __init__(self):
        super().__init__('hardware_online_slam')
        self.declare_parameter('yaw_scale', 1.0)
        self.declare_parameter('auto_save_on_lap', True)
        self.declare_parameter('min_lap_distance_m', 8.0)
        self.yaw_scale = float(self.get_parameter('yaw_scale').value)
        self.auto_save_on_lap = self.get_parameter('auto_save_on_lap').value
        self.min_lap_distance = float(self.get_parameter('min_lap_distance_m').value)

        self.resolution = 0.05
        self.origin = np.array([-15.0, -15.0])
        # Planar offset in the course launch's base_link -> laser transform.
        self.laser_offset_x = 0.27
        self.log_odds = np.zeros((600, 600), dtype=np.float32)
        self.pose = np.zeros(3)
        self.prev_scan_odom = None
        self.last_keyframe = None
        self.driven_path = []
        self.closest_return_dist = float('inf')
        self.start_keyframe = None
        self.start_likelihood = None
        self.distance_travelled = 0.0
        self.left_start_zone = False
        self.lap_completed = False
        self.saved = False

        self.odom_history = deque(maxlen=300)
        self.pending_scan = None
        self.last_scan_time = -1
        self.max_odom_gap_ns = 200_000_000

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos_profile_sensor_data
        )
        self.map_pub = self.create_publisher(
            OccupancyGrid, '/map',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.map_timer = self.create_timer(1.0, self.publish_map)
        self.get_logger().info('Mapping started. RViz Fixed Frame: track_map.')

    def odom_callback(self, msg):
        t = stamp_ns(msg.header)
        if self.lap_completed or (self.odom_history and t <= self.odom_history[-1][0]):
            return
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = np.arctan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y * q.y + q.z * q.z),
        )
        pose = np.array([position.x, position.y, yaw])
        if np.isfinite(pose).all():
            self.odom_history.append((t, pose))
            self.process_pending_scan()

    def scan_callback(self, msg):
        t = stamp_ns(msg.header)
        if self.lap_completed or t <= self.last_scan_time:
            return
        if self.pending_scan is None or t >= self.pending_scan[0]:
            self.pending_scan = (t, msg)
        self.process_pending_scan()

    def process_pending_scan(self):
        if self.pending_scan is None or not self.odom_history:
            return
        t, msg = self.pending_scan
        if t > self.odom_history[-1][0]:
            return  # Wait for the next odometry sample.
        self.pending_scan = None
        newer_t, newer = self.odom_history[-1]
        for older_t, older in reversed(self.odom_history):
            if older_t == t:
                self.last_scan_time = t
                self.integrate_scan(msg, older)
                return
            if older_t < t:
                gap = newer_t - older_t
                if gap <= self.max_odom_gap_ns:
                    weight = (t - older_t) / gap
                    pose = older + weight * (newer - older)
                    pose[2] = wrap(older[2] + weight * wrap(newer[2] - older[2]))
                    self.last_scan_time = t
                    self.integrate_scan(msg, pose)
                    return
                break
            newer_t, newer = older_t, older
        self.get_logger().warning(
            'Dropped scan: no nearby odometry at its timestamp.',
            throttle_duration_sec=2.0,
        )

    def project(self, pose, ranges, angles):
        yaw = pose[2]
        start = pose[:2] + self.laser_offset_x * np.array([np.cos(yaw), np.sin(yaw)])
        headings = yaw + angles
        points = start + ranges[:, None] * np.column_stack((np.cos(headings), np.sin(headings)))
        return start, points

    def to_cells(self, points):
        return np.floor((points - self.origin) / self.resolution).astype(int)

    def in_bounds(self, x, y):
        height, width = self.log_odds.shape
        return (0 <= x) & (x < width) & (0 <= y) & (y < height)

    def score(self, pose, ranges, angles, likelihood):
        _, points = self.project(pose, ranges, angles)
        x, y = self.to_cells(points).T
        valid = self.in_bounds(x, y)
        return np.sum(likelihood[y[valid], x[valid]]) / len(ranges)

    def scan_match(self, ranges, angles):
        if self.last_keyframe is None or len(ranges) < 20:
            return self.pose
        likelihood = occupied_likelihood(self.log_odds > 1.2)
        baseline = self.score(self.pose, ranges, angles, likelihood)
        best_score, best_pose = baseline, self.pose
        for dyaw in np.deg2rad([0, -3, 3, -6, 6]):
            for dx in [0.0, -0.05, 0.05, -0.10, 0.10, -0.15, 0.15]:
                for dy in [0.0, -0.05, 0.05, -0.10, 0.10, -0.15, 0.15]:
                    candidate = self.pose + [dx, dy, dyaw]
                    penalty = 0.25 * np.hypot(dx, dy) + 0.4 * abs(dyaw)
                    score = self.score(candidate, ranges, angles, likelihood) - penalty
                    if score > best_score:
                        best_score, best_pose = score, candidate
        if best_score >= 0.35 and best_score - baseline >= 0.04:
            best_pose[2] = wrap(best_pose[2])
            return best_pose
        return self.pose

    def integrate_scan(self, msg, odom):
        if self.prev_scan_odom is not None:
            prev = self.prev_scan_odom
            delta = odom[:2] - prev[:2]
            self.distance_travelled += np.linalg.norm(delta)
            self.pose[:2] += rotate(delta, self.pose[2] - prev[2])
            self.pose[2] = wrap(self.pose[2] + self.yaw_scale * wrap(odom[2] - prev[2]))
        self.prev_scan_odom = odom

        if self.last_keyframe is not None:
            delta = self.pose - self.last_keyframe
            if np.linalg.norm(delta[:2]) < 0.12 and abs(wrap(delta[2])) < np.deg2rad(4.5):
                return

        ranges = np.asarray(msg.ranges)
        if not (
            np.isfinite([msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max]).all()
            and msg.angle_increment > 0.0 and 0.0 <= msg.range_min < msg.range_max
        ):
            return
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        valid = (
            np.isfinite(ranges) & (np.abs(angles) <= np.deg2rad(110))
            & (ranges >= max(0.18, msg.range_min)) & (ranges <= msg.range_max)
        )
        ranges, angles = ranges[valid], angles[valid]
        if len(ranges) < 20:
            return

        hit = ranges <= 3.5
        hit_ranges, hit_angles = ranges[hit][::3], angles[hit][::3]
        self.pose = self.scan_match(hit_ranges, hit_angles)
        self.last_keyframe = self.pose.copy()
        self.update_grid(np.minimum(ranges, 3.5), angles, hit)
        self.check_checkpoint(hit_ranges, hit_angles)

    def update_grid(self, ranges, angles, hit):
        laser, points = self.project(self.pose, ranges, angles)
        x0, y0 = self.to_cells(laser)
        endpoints = self.to_cells(points)
        free = np.zeros_like(self.log_odds, dtype=bool)
        occupied = np.zeros_like(free)
        for (x1, y1), measured_hit in zip(endpoints, hit):
            steps = max(abs(x1 - x0), abs(y1 - y0))
            if steps > 0:
                ray = np.linspace((x0, y0), (x1, y1), steps + 1, dtype=float)
                if measured_hit:
                    ray = ray[:-1]
                x, y = np.rint(ray).astype(int).T
                valid = self.in_bounds(x, y)
                free[y[valid], x[valid]] = True
            if measured_hit and self.in_bounds(x1, y1):
                occupied[y1, x1] = True
        # Each keyframe updates each cell once; a hit wins over free rays.
        self.log_odds[free & ~occupied] -= 0.5
        self.log_odds[occupied] += 1.5
        np.clip(self.log_odds, -6, 12, out=self.log_odds)

    def check_checkpoint(self, ranges, angles):
        if not self.driven_path or np.linalg.norm(self.pose[:2] - self.driven_path[-1]) > 0.12:
            self.driven_path.append(self.pose[:2].copy())
        if self.start_keyframe is None:
            if len(ranges) < 20:
                return
            self.start_keyframe = self.pose.copy()
            _, points = self.project(self.pose, ranges, angles)
            x, y = self.to_cells(points).T
            valid = self.in_bounds(x, y)
            occupied = np.zeros_like(self.log_odds, dtype=bool)
            occupied[y[valid], x[valid]] = True
            self.start_likelihood = occupied_likelihood(occupied)
            return
        if not self.auto_save_on_lap:
            return
        delta = self.pose - self.start_keyframe
        distance = np.linalg.norm(delta[:2])
        self.left_start_zone |= distance > 3.5
        if self.left_start_zone and self.distance_travelled >= self.min_lap_distance:
            if distance < 2.0:
                self.closest_return_dist = min(self.closest_return_dist, distance)
            strict_match = (
                distance < 0.85 and abs(wrap(delta[2])) < np.deg2rad(20)
                and len(ranges) >= 20
                and self.score(self.pose, ranges, angles, self.start_likelihood) >= 0.4
            )
            hardware_loop_match = (
                self.closest_return_dist < 1.95
                and distance > self.closest_return_dist + 0.15
                and abs(wrap(delta[2])) < np.deg2rad(45)
            )
            if strict_match or hardware_loop_match:
                self.get_logger().info(f'Lap completed (dist={distance:.2f}m). Saving map & centerline.')
                self.save_map_and_extract()
                self.lap_completed = self.saved

    def occupancy(self):
        grid = np.full(self.log_odds.shape, -1, dtype=np.int8)
        grid[self.log_odds < -0.6] = 0
        grid[self.log_odds > 1.8] = 100
        return grid

    def publish_map(self):
        grid = self.occupancy()
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'track_map'
        msg.info.height, msg.info.width = grid.shape
        msg.info.resolution = self.resolution
        msg.info.origin.position.x, msg.info.origin.position.y = map(float, self.origin)
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.ravel().tolist()
        self.map_pub.publish(msg)

    def save_map_and_extract(self):
        if self.saved:
            return
        if self.last_keyframe is None:
            self.get_logger().error('No synchronized scan was integrated; no map saved.')
            return
        grid = self.occupancy()
        run_dir = Path(tempfile.mkdtemp(prefix='track_mapping_', dir=Path.cwd()))
        image = np.full(grid.shape, 205, dtype=np.uint8)
        image[grid == 0] = 254
        image[grid == 100] = 0
        Image.fromarray(np.flipud(image)).save(run_dir / 'real_track_map.png')
        (run_dir / 'real_track_map.yaml').write_text(yaml.safe_dump({
            'image': 'real_track_map.png',
            'resolution': self.resolution,
            'origin': [*map(float, self.origin), 0.0],
            'negate': 0,
            'occupied_thresh': 0.65,
            'free_thresh': 0.25,
        }))
        self.saved = True
        self.get_logger().info(f'Map saved in {run_dir}')

        extractor = Path(__file__).resolve().parents[1] / 'scripts' / 'extract_centerline.py'
        if not extractor.is_file():
            self.get_logger().error(f'Centerline extractor not found: {extractor}')
            return

        # Keep the extractor's files separate until the path has been checked.
        with tempfile.TemporaryDirectory(dir=run_dir) as tmp:
            work = Path(tmp)
            for name in ('real_track_map.yaml', 'real_track_map.png'):
                (work / name).symlink_to(run_dir / name)
            try:
                subprocess.run(
                    [sys.executable, str(extractor), 'real_track_map.yaml'],
                    cwd=work, check=True, timeout=30,
                )
                csv_path = work / 'centerline_waypoints.csv'
                preview = work / 'centerline_preview.png'
                if csv_path.is_file() and centerline_in_free_space(
                    csv_path, grid, self.origin, self.resolution
                ):
                    csv_path.replace(run_dir / csv_path.name)
                    if preview.is_file():
                        preview.replace(run_dir / preview.name)
                    self.get_logger().info('Centerline CSV passed the grid check.')
                    return
                if preview.is_file():
                    preview.replace(run_dir / 'centerline_rejected.png')
                if self._generate_snapped_centerline(run_dir, grid):
                    self.get_logger().info('Generated loop-closed & wall-centered centerline CSV.')
                    return
                self.get_logger().warning(
                    'Centerline missing or crosses occupied/unknown space; CSV withheld.'
                )
            except (OSError, subprocess.SubprocessError) as exc:
                self.get_logger().error(f'Centerline extraction failed: {exc}')


    def _generate_snapped_centerline(self, run_dir, grid):
        if len(self.driven_path) < 20:
            return False
        try:
            from scipy.ndimage import binary_closing, distance_transform_edt
            from scipy.interpolate import splprep, splev
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt

            pts = np.array(self.driven_path, dtype=float)
            drift = pts[-1] - pts[0]
            weights = np.linspace(0.0, 1.0, len(pts))[:, None]
            pts_closed = pts - weights * drift

            # 利用距離場把每個閉環軌跡點吸附到白色通道正中央（遠離左右牆壁）
            free_mask = binary_closing(grid == 0, structure=np.ones((5, 5)))
            dist_field = distance_transform_edt(free_mask)
            h, w = grid.shape
            snapped = []
            search_r = int(round(0.65 / self.resolution))
            for wx, wy in pts_closed:
                cx = int(round((wx - self.origin[0]) / self.resolution))
                cy = int(round((wy - self.origin[1]) / self.resolution))
                x0, x1 = max(0, cx - search_r), min(w, cx + search_r + 1)
                y0, y1 = max(0, cy - search_r), min(h, cy + search_r + 1)
                patch = dist_field[y0:y1, x0:x1]
                if patch.size > 0 and patch.max() > 0:
                    py, px = np.unravel_index(np.argmax(patch), patch.shape)
                    sx_w = (x0 + px) * self.resolution + self.origin[0]
                    sy_w = (y0 + py) * self.resolution + self.origin[1]
                    snapped.append([sx_w, sy_w])
                else:
                    snapped.append([wx, wy])
            snapped = np.array(snapped)

            tck, _ = splprep([snapped[:, 0], snapped[:, 1]], s=0.10, per=True)
            sx, sy = splev(np.linspace(0, 1, 250, endpoint=False), tck)
            sx, sy = np.append(sx, sx[0]), np.append(sy, sy[0])
            yaws = np.degrees(np.arctan2(np.gradient(sy), np.gradient(sx)))
            vels = np.full_like(sx, 1.5)

            csv_path = run_dir / 'centerline_waypoints.csv'
            np.savetxt(csv_path, np.column_stack([sx, sy, yaws, vels]), delimiter=',', fmt='%.4f')

            if not centerline_in_free_space(csv_path, grid, self.origin, self.resolution):
                csv_path.unlink(missing_ok=True)
                return False

            img = np.full(grid.shape, 205, dtype=np.uint8)
            img[grid == 0] = 254
            img[grid == 100] = 0
            plt.figure(figsize=(8, 8))
            plt.imshow(img, cmap='gray', origin='lower',
                       extent=[self.origin[0], self.origin[0] + w * self.resolution,
                               self.origin[1], self.origin[1] + h * self.resolution])
            plt.plot(sx, sy, 'r-', linewidth=2.5, label='Snapped Centerline (250 pts)')
            plt.legend()
            plt.title('Auto-Generated Track Centerline')
            plt.savefig(run_dir / 'centerline_preview.png', dpi=150, bbox_inches='tight')
            plt.close()
            return True
        except Exception as exc:
            self.get_logger().warning(f'Snapped centerline fallback failed: {exc}')
            return False


def main(args=None):
    # Let Python handle Ctrl+C so saving runs while the ROS context is still live.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ScanMatchingSLAM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.save_map_and_extract()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
