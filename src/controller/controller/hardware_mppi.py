from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
import torch
import time


class HARDWARE_MPPI:
    def __init__(self, device=None):
        # kinematics model
        self.state = np.array([0.0, 0.0, 0.0])  # x, y, theta
        self.u = np.array([0.0, 0.0])  # last applied v, steer
        self.dt = 0.05  # 20Hz
        self.wheelbase = 0.33
        self.lidar_x = 0.27  # laser is 0.27 m forward of the rear axle
        self.odom = None

        # diagnostics:
        self.ess = 0.0
        # logging
        self.logging = []
        self.lat_cost = None
        self.progress_cost = None
        self.heading_cost = None
        self.lidar_costs = None

        # scan. The point buffer has a fixed size so the CUDA graph can keep
        # reading it; execute() fills it from the latest scan before each replay.
        self.curr_scan = None
        self.r_car = 0.15  # half-width of the kit, ~0.30 m overall
        self.r_pad = 0.35 # base 0.3
        self.w_pad = 50.0
        self.w_hard = 1e4
        self.body_offsets = (0.0, 0.15, 0.30)
        self.t_stride = 2
        self.beam_strides = 2
        self.max_pts = 1080
        self.min_scan_dist = 0.20  # past chassis returns, short of the nose


        # control optimization
        self.num_iters = 2
        self.num_samples = 750
        self.horizon = 32
        self.temp = 3.0
        # standard deviations of the control noise (m/s, rad)
        self.std_v = 0.1
        self.std_d = 0.1
        self.v_lim = 4.0
        self.delta_lim = 0.52
        self.beta = 0.65
        self.v_desired = 1.25
        self.a_max = 4.0
        self.decel_max = 4.0

        # cost weights
        self.heading_cost_weight = 5.0  # steering-rate penalty
        self.goal_weight = 10.0
        self.progress_weight = 2.0
        self.lateral_accel_weight = 2.0

        if device is None:
            device = "cuda" if torch.cuda.is_available() else "cpu"
        self.device = torch.device(device)

        # SCAN OFFSETS
        self.offset_tensor = torch.tensor(self.body_offsets, device=self.device, dtype=torch.float32).view(1, 1, -1, 1)
        self._pts = torch.zeros((self.max_pts, 2), device=self.device, dtype=torch.float32)
        self._pts_mask = torch.zeros(self.max_pts, device=self.device, dtype=torch.float32)

        # waypoint is (x, y). yaw is not part of the distance.
        self.goal = torch.tensor([15.0, 0.0], device=self.device, dtype=torch.float32)
        self._noise_scale = torch.tensor(
            [self.std_v, self.std_d], device=self.device, dtype=torch.float32
        )
        # warm start the trajectory
        a_ramp = 1.5                                   # m/s^2, roughly what the car can really do
        v0 = 0.0                                       # current measured speed at startup
        tt = (torch.arange(self.horizon, device=self.device) + 1) * self.dt
        self.ctrl_seq = torch.zeros((self.horizon, 2), device=self.device, dtype=torch.float32)
        self.ctrl_seq[:, 0] = torch.clamp(v0 + a_ramp * tt, max=self.v_desired)

        k, h = self.num_samples, self.horizon
        self._eps = torch.empty((k, h, 2), device=self.device, dtype=torch.float32)
        self._ctrl = torch.empty((k, h, 2), device=self.device, dtype=torch.float32)
        self._states = torch.empty((k, h, 3), device=self.device, dtype=torch.float32)
        self._costs = torch.empty(k, device=self.device, dtype=torch.float32)
        self._weights = torch.empty(k, device=self.device, dtype=torch.float32)
        self._weighted_noise = torch.empty((h, 2), device=self.device, dtype=torch.float32)
        # Addresses the CUDA graph reads and writes. Replacing these tensors
        # (or changing K, H, iters, or the Python cost weights) needs a new capture.
        self._state_in = torch.zeros(3, device=self.device, dtype=torch.float32)
        self._nominal_in = torch.zeros((h, 2), device=self.device, dtype=torch.float32)
        self._last_delta = torch.zeros(k, device=self.device, dtype=torch.float32)
        self._graph = None
        self._graph_out = None
        self.warmup()



    def set_goal(self, x, y):
        # In place so a captured graph keeps reading this storage.
        self.goal.copy_(torch.tensor([float(x), float(y)], device=self.device, dtype=torch.float32))

    def reset_state(self, state):
        self.state = np.asarray(state, dtype=np.float64).reshape(3).copy()

    def reset_pose(self, pose):
        self.state = np.asarray(pose, dtype=np.float64).reshape(3).copy()

    def max_errs(self):
        return None, None, None

    def save_scan(self, scan):
        self.curr_scan = scan

    def parse_scan(self, scan):
        # Writes the current scan into the fixed buffer, in the world frame.
        # Called from execute(), outside the graph: a replay does not run this.
        self._pts_mask.zero_()
        if scan is None:
            return
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        n = ranges.shape[0]
        angles = scan.angle_min + np.arange(n, dtype=np.float32) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges > self.min_scan_dist) & (ranges < scan.range_max)
        ranges = ranges[valid][::self.beam_strides]
        angles = angles[valid][::self.beam_strides]
        if ranges.size == 0:
            return
        if ranges.size > self.max_pts:
            ranges = ranges[:self.max_pts]
            angles = angles[:self.max_pts]
        lx = ranges * np.cos(angles) + self.lidar_x
        ly = ranges * np.sin(angles)
        px, py, th = float(self.state[0]), float(self.state[1]), float(self.state[2])
        c, s = np.cos(th), np.sin(th)
        world = np.stack([px + c * lx - s * ly, py + s * lx + c * ly], axis=1).astype(np.float32)
        m = world.shape[0]
        self._pts[:m].copy_(torch.from_numpy(world))
        self._pts_mask[:m] = 1.0

    def lidar_cost(self, state):
        # Same shapes every call, so this can live inside the CUDA graph.
        # Masked-out slots are pushed far away and drop out of the min.
        xy = state[:, ::self.t_stride, :2]
        yaw = state[:, ::self.t_stride, 2]
        k, tp, _ = xy.shape
        heading = torch.stack([torch.cos(yaw), torch.sin(yaw)], -1).unsqueeze(2)  # (K,T',1,2)
        body = xy.unsqueeze(2) + self.offset_tensor * heading                      # (K,T',B,2)
        b = body.shape[2]

        d = torch.cdist(body.reshape(-1, 2), self._pts)
        d = d + (1.0 - self._pts_mask) * 1.0e3
        d = d.min(dim=1).values.view(k, tp, b).min(dim=2).values                   # (K,T')

        soft = torch.clamp(self.r_pad - d, min=0.0).square() * self.w_pad
        collided = (d < self.r_car).any(dim=1)
        lidar_cost = soft.sum(dim=1) * self.t_stride
        self.lidar_costs = lidar_cost.mean()
        return lidar_cost, collided


    def set_odom(self, odom):
        self.odom = odom
        r = R.from_quat([self.odom.pose.pose.orientation.x,
                        self.odom.pose.pose.orientation.y,
                        self.odom.pose.pose.orientation.z,
                        self.odom.pose.pose.orientation.w])
        rpy = r.as_euler('xyz', degrees=False)
        odom_state = [self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, rpy[2]]
        self.state = odom_state

    def update_state_batch(self, state, u):
        # state (K, 3), u (K, 2) -> next state (K, 3)
        v = u[:, 0]
        delta = u[:, 1]
        theta = state[:, 2]
        return torch.stack(
            (
                state[:, 0] + v * torch.cos(theta) * self.dt,
                state[:, 1] + v * torch.sin(theta) * self.dt,
                state[:, 2] + v * torch.tan(delta) / self.wheelbase * self.dt,
            ),
            dim=1,
        )

    def loss_batch(self, state, control, prev_delta):
        # Distance of the predicted position to the waypoint, plus a penalty on
        # how fast the steering command changes. Yaw stays out of this norm.
        # pos = torch.linalg.norm(state[..., :2] - self.goal[:2], dim=-1)
        v = control[..., 0]
        progress = (v - self.v_desired)**2 * self.progress_weight
        steer_rate = (control[..., 1] - prev_delta).square() * self.heading_cost_weight
        a_y = control[..., 0].square() * torch.tan(control[..., 1]).abs() / self.wheelbase          # (K,T)
        cost_lat = torch.relu(a_y - self.a_max).square() * self.lateral_accel_weight
        # cost_lat = 0.0
        self.lat_cost = cost_lat.mean()
        self.progress_cost = progress.mean()
        self.heading_cost = steer_rate.mean()
        return progress + steer_rate

    def terminal_cost_batch(self, state):
        # return torch.linalg.norm(state[:, :2] - self.goal[:2], dim=1) * self.goal_weight
        return torch.zeros(state.shape[0], device=self.device, dtype=torch.float32).sum()

    def _sample_controls(self, nominal):
        self._eps.normal_()
        self._eps.mul_(self._noise_scale)
        self._ctrl[:, 0].copy_(nominal[0] + self._eps[:, 0])
        self._ctrl[:, 0, 0].clamp_(0.0, self.v_lim)
        self._ctrl[:, 0, 1].clamp_(-self.delta_lim, self.delta_lim)
        for t in range(1, self.horizon):
            noised = nominal[t] + self._eps[:, t]
            blended = self.beta * noised + (1.0 - self.beta) * self._ctrl[:, t - 1]
            self._ctrl[:, t].copy_(blended)
            self._ctrl[:, t, 0].clamp_(0.0, self.v_lim)
            self._ctrl[:, t, 1].clamp_(-self.delta_lim, self.delta_lim)
        tan_d = torch.tan(nominal[:, 1].abs()).clamp_min(1e-3)    # overall steering maximums
        # tan_d = torch.tan(self._ctrl[:, :, 1].abs()).clamp_min(1e-3) # per sample steering max, prefeers straight
        v_lat = torch.sqrt(self.a_max * self.wheelbase / tan_d)
        self._ctrl[:, :, 0] = torch.minimum(self._ctrl[:, :, 0], v_lat).clamp(0.0, self.v_lim)
        # Weight the noise that was actually rolled out (after smoothing and clamps).
        self._eps.copy_(self._ctrl - nominal.unsqueeze(0))

    def warmup(self):
        # The horizon loop is sequential, so the GPU never sees a big matmul.
        # Steady-state time is Python launching a kernel per step. A CUDA graph
        # records that launch sequence once and replays it. The three eager
        # calls reserve allocator blocks before capture; they are not the speedup.
        if self.device.type != "cuda":
            return
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(3):
                self.control(self._state_in, self._nominal_in)
        torch.cuda.current_stream().wait_stream(stream)
        self._graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(self._graph):
            self._graph_out = self.control(self._state_in, self._nominal_in)

    def control(self, state, control_seq):
        state = torch.as_tensor(state, dtype=torch.float32, device=self.device).detach()
        nominal = torch.as_tensor(control_seq, dtype=torch.float32, device=self.device).detach().clone()
        last_delta = self._last_delta

        for _ in range(self.num_iters):
            self._sample_controls(nominal)                     # _ctrl: (K,T,2)

            # 1) sequential part: dynamics only
            curr = state.unsqueeze(0).expand(self.num_samples, 3)
            for t in range(self.horizon):
                curr = self.update_state_batch(curr, self._ctrl[:, t])
                self._states[:, t].copy_(curr)

            # 2) batched part: all costs over (K,T) at once
            delta = self._ctrl[..., 1]                                       # (K,T)
            prev = torch.cat([last_delta.unsqueeze(1), delta[:, :-1]], 1)    # (K,T)
            INF = float("inf")

            cost = self.loss_batch(self._states, self._ctrl, prev).sum(1)
            lidar_cost, collided = self.lidar_cost(self._states)
            cost = cost + lidar_cost + self.terminal_cost_batch(self._states[:, -1])
            self._costs.copy_(cost)

            alive = ~collided
            any_alive = alive.any()                      # 0-d bool tensor, stays on GPU

            # masked min WITHOUT boolean indexing (costs[alive] has a data-dependent shape -> sync)
            rho = torch.where(alive, self._costs, torch.full_like(self._costs, INF)).min()
            rho = torch.where(any_alive, rho, self._costs.min())      # avoid inf when nothing survives

            z = -(self._costs - rho) / self.temp
            z = torch.where(alive, z, torch.full_like(z, -INF))
            z = torch.where(any_alive, z, torch.zeros_like(z))        # none alive -> uniform, avoids softmax NaN
            torch.softmax(z, dim=0, out=self._weights)

            torch.sum(self._weights[:, None, None] * self._eps, dim=0, out=self._weighted_noise)
            nominal.add_(self._weighted_noise)
            # brake_v is precomputed per step from the current speed: (T,)
            # v0 is a static GPU tensor (see below)
            brake_v = (self.u[0] - self.decel_max * (torch.arange(1, self.horizon+1, device=self.device)*self.dt)).clamp_min(0.0)       # self._tt = (arange(1,T+1)*dt), built once
            nominal[:, 0] = torch.where(any_alive, nominal[:, 0], brake_v)
            nominal[:, 1] = torch.where(any_alive, nominal[:, 1], self._last_delta[0].expand(self.horizon))

            tan_d = torch.tan(nominal[:, 1].abs()).clamp_min(1e-3)
            v_lat = torch.sqrt(self.a_max * self.wheelbase / tan_d)
            nominal[:, 0] = torch.minimum(nominal[:, 0], v_lat).clamp(0.0, self.v_lim)

            nominal[:, 0].clamp_(0.0, self.v_lim)
            nominal[:, 1].clamp_(-self.delta_lim, self.delta_lim)

            self.ess = 1.0 / (self._weights ** 2).sum().clamp_min(1e-12)
            # self.alive_frac = alive.float().mean()
            # self.any_alive = any_alive
        return nominal

    def execute(self):
        start_time = time.perf_counter()
        # Outside the graph: Python does not run again on replay.
        self.parse_scan(self.curr_scan)
        self._last_delta.fill_(float(self.u[1]))
        if self._graph is None:
            nominal = self.control(self.state, self.ctrl_seq)
        else:
            self._state_in.copy_(torch.as_tensor(self.state, dtype=torch.float32, device=self.device))
            self._nominal_in.copy_(self.ctrl_seq)
            self._graph.replay()
            nominal = self._graph_out
        v = nominal[0, 0].item()
        delta = nominal[0, 1].item()
        self.u[0] = v
        self.u[1] = delta
        # receding horizon: the next tick starts from what is now the second action
        self.ctrl_seq[:-1].copy_(nominal[1:])
        self.ctrl_seq[-1].copy_(nominal[-1])
        end_time = time.perf_counter()
        self.std_d = 0.05 * np.clip(v/2, 0.3, 1.0)
        self.logging.append((v, delta, self.ess.item(), self.lat_cost.item(), self.progress_cost.item(), self.heading_cost.item(), self.lidar_costs.item(), end_time))
        print(f"Control time: {end_time - start_time}, ESS: {self.ess}, self.u: {self.u}")
        print(f"lat_cost: {self.lat_cost}, progress_cost: {self.progress_cost}, heading_cost: {self.heading_cost}, lidar_costs: {self.lidar_costs}")
        return v, delta
