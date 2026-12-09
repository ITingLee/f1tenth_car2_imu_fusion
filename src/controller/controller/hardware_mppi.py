from pathlib import Path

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
    def __init__(self, device=None, mode="reactive", waypoint_file="", cte_weight=None, track_progress_weight=None):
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
        self.r_pad = 0.30 # base 0.3
        self.w_pad = 50.0
        self.w_hard = 1e4
        self.body_offsets = (0.0, 0.15, 0.30)
        self.t_stride = 2
        self.waypoint_stride = 4
        self.beam_strides = 2
        self.max_pts = 1080
        self.min_scan_dist = 0.20  # past chassis returns, short of the nose


        # control optimization
        self.num_iters = 2
        self.num_samples = 750
        self.horizon = 32
        self.temp = 2.85
        # standard deviations of the control noise (m/s, rad)
        self.std_v = 0.1
        self.std_d = 0.1
        self.v_lim = 4.0
        self.delta_lim = 0.52
        self.beta = 0.65
        self.v_slow = 1.0
        self.v_fast = 1.50
        self.v_desired = self.v_fast
        self.a_max = 4.0
        self.decel_max = 4.0

        # cost weights
        self.heading_cost_weight = 5.0  # steering-rate penalty
        self.goal_weight = 10.0
        self.progress_weight = 2.0
        self.lateral_accel_weight = 2.0
        # Waypoint mode only. cte is m^2 of crosstrack per rollout step.
        # track_progress_weight is cost per meter of along-track advance; the
        # term is negated so minimizing the objective moves the car forward.
        self.cte_weight = 10.0
        self.track_progress_weight = 2.0
        # Heading target from the current scan: center of the widest gap the car
        # fits through, inside ±90°. Empty cones count as clearance_cap, not infinity.
        self.clearance_heading_weight = 2.0
        self.clearance_cap = 3.0
        self.gap_slack = 0.5
        self.heading_bias = 2.0   # bins of width a gap loses per radian off the nose
        self.gap_smooth = 0.5     # EMA; also keeps an equal gap from flipping sides
        self.n_headings = 61
        # The gap bearing is from the current scan. After ~0.5 s a corridor can
        # open into a turn, so later yaw is not pulled back onto this heading.
        self.heading_cost_steps = 10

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
        # Fixed-shape buffers for the gap heading. _bearing is written in execute()
        # and read by the captured graph, same as _pts.
        alphas = torch.linspace(-0.5 * torch.pi, 0.5 * torch.pi, self.n_headings, device=self.device)
        self._alphas = alphas
        self._cos_alpha = torch.cos(alphas)
        self._sin_alpha = torch.sin(alphas)
        self._run_ids = torch.arange(1, self.n_headings + 1, device=self.device)
        self._alpha_ema = torch.zeros((), device=self.device)
        self._bearing = torch.zeros((), device=self.device)
        self.clearance_heading_cost = torch.zeros((), device=self.device)
        self._heading_mask = torch.zeros(self.horizon, device=self.device)
        self._heading_mask[:self.heading_cost_steps] = 1.0

        # Mode is fixed before the CUDA graph is captured. "waypoint" loads a
        # closed centerline once; "reactive" keeps the gap-following objective.
        mode = str(mode).strip().lower().replace("-", "_")
        if mode == "waypoint_tracking":
            mode = "waypoint"
        if mode not in ("reactive", "waypoint"):
            raise ValueError("mode must be 'reactive' or 'waypoint'")
        self.mode = mode
        self.waypoint_file = str(waypoint_file or "")
        self.waypoint_count = 0
        self.track_length = 0.0
        self._cte_ref = 0.0
        if cte_weight is not None:
            self.cte_weight = float(cte_weight)
        if track_progress_weight is not None:
            self.track_progress_weight = float(track_progress_weight)
        if self.mode == "waypoint":
            self.load_waypoints(self.waypoint_file)
        self.warmup()



    def set_goal(self, x, y):
        # In place so a captured graph keeps reading this storage.
        self.goal.copy_(torch.tensor([float(x), float(y)], device=self.device, dtype=torch.float32))

    def load_waypoints(self, path):
        # Headerless x_m, y_m, yaw_deg. Row order is the driven direction.
        # Yaw is the recorded tangent; crosstrack and progress use the polyline,
        # which already carries that direction. The loop is always closed: a
        # repeated final point is dropped, and the last point connects to the first.
        file_path = Path(path).expanduser()
        if not str(path).strip():
            raise ValueError(
                "waypoint mode needs a CSV path, for example "
                "--ros-args -p mode:=waypoint "
                "-p waypoint_file:=/path/to/centerline_waypoints.csv"
            )
        if not file_path.is_file():
            raise ValueError(f"waypoint file not found: {file_path}")
        try:
            data = np.loadtxt(file_path, delimiter=",", dtype=np.float64)
        except ValueError as exc:
            raise ValueError(
                f"{file_path} must be a headerless CSV with columns x_m, y_m, yaw_deg"
            ) from exc
        if data.ndim == 1:
            data = data.reshape(1, -1)
        if data.shape[1] < 3 or not np.isfinite(data[:, :3]).all():
            raise ValueError(f"{file_path} must have finite columns x_m, y_m, yaw_deg")
        xy = data[:, :2].copy()
        if xy.shape[0] >= 2 and np.linalg.norm(xy[0] - xy[-1]) <= 1e-3:
            xy = xy[:-1]
        if xy.shape[0] < 3:
            raise ValueError(f"{file_path} needs at least 3 distinct waypoints to close a loop")
        segment = np.roll(xy, -1, axis=0) - xy
        segment_length = np.linalg.norm(segment, axis=1)
        if np.any(segment_length < 1e-6):
            raise ValueError(f"{file_path} has a zero-length segment")
        arc = np.cumsum(segment_length) - segment_length
        self._wp = torch.tensor(xy, device=self.device, dtype=torch.float32)
        self._seg = torch.tensor(segment, device=self.device, dtype=torch.float32)
        self._seg_len = torch.tensor(segment_length, device=self.device, dtype=torch.float32)
        self._seg_len2 = (self._seg * self._seg).sum(-1).clamp_min(1e-12)
        self._s = torch.tensor(arc, device=self.device, dtype=torch.float32)
        self._track_length = self._seg_len.sum()
        # Filled in execute() before each replay. The graph reads this storage.
        self._s_ref = torch.zeros((), device=self.device, dtype=torch.float32)
        self.waypoint_count = int(xy.shape[0])
        self.track_length = float(self._track_length.detach().item())
        self.waypoint_file = str(file_path)

    def project_track(self, xy):
        # xy (..., 2) -> crosstrack distance (...), arc length (...) on the closed polyline.
        relative = xy.unsqueeze(-2) - self._wp
        blend = ((relative * self._seg).sum(-1) / self._seg_len2).clamp(0.0, 1.0)
        dist2 = (relative - blend.unsqueeze(-1) * self._seg).square().sum(-1)
        nearest = dist2.argmin(dim=-1)
        pick = nearest.unsqueeze(-1)
        crosstrack = dist2.gather(-1, pick).squeeze(-1).clamp_min(0.0).sqrt()
        arc = (self._s + blend * self._seg_len).gather(-1, pick).squeeze(-1)
        return crosstrack, arc

    def arc_delta(self, arc, reference):
        # Signed advance in (-L/2, L/2]. Crossing the start line stays continuous.
        delta = arc - reference
        return delta - self._track_length * torch.round(delta / self._track_length)

    def update_track_reference(self, pose):
        # Progress of every sample is measured from where the car is now.
        crosstrack, arc = self.project_track(pose[:2])
        self._s_ref.copy_(arc.reshape(()))
        self._cte_ref = float(crosstrack.reshape(()).item())

    def waypoint_tracking_cost(self, state, control):
        # Stage cost on the rollout. Crosstrack pulls each predicted position onto
        # the centerline. Progress is the arc-length advance of those positions,
        # negated so the minimizer drives forward. Per-step advance, rather than
        # one unwrap over the whole horizon, stays valid when a short loop is
        # longer than the horizon but a single step is not. The step length caps
        # a nearest-point jump where the loop passes near itself.
        # Coarser than the lidar stride. Crosstrack is a per-step penalty, so the
        # sampled steps are scaled by the stride. Progress already spans the
        # skipped steps, because it is the arc change between sampled positions.
        stride = self.waypoint_stride
        crosstrack, arc = self.project_track(state[:, ::stride, :2])
        cte_cost = crosstrack.square() * self.cte_weight
        arc_prev = torch.cat([self._s_ref.expand(arc.shape[0], 1), arc[:, :-1]], dim=1)
        advance = self.arc_delta(arc, arc_prev)
        traveled = torch.cumsum(control[..., 0], dim=1) * self.dt
        traveled = traveled[:, ::stride]
        previous = torch.cat([
            torch.zeros(traveled.shape[0], 1, device=traveled.device, dtype=traveled.dtype),
            traveled[:, :-1],
        ], dim=1)
        limit = (traveled - previous) * 1.25
        advance = torch.minimum(torch.maximum(advance, -limit), limit)
        progress = -advance * self.track_progress_weight
        self.cte_cost = cte_cost.mean()
        self.progress_cost = progress.mean()
        tracking = torch.zeros(state.shape[0], state.shape[1], device=state.device, dtype=state.dtype)
        tracking[:, ::stride] = cte_cost * stride + progress
        return tracking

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

    def update_clearance_bearing(self, pose):
        # Clearance along each heading in ±90° is the nearest return inside the
        # car's half-width. A single long beam does not open a gap unless the
        # whole width is clear. No return is capped, so a missing wall cannot
        # outrank a real corridor that already reaches clearance_cap.
        dx = self._pts[:, 0] - pose[0]
        dy = self._pts[:, 1] - pose[1]
        yaw = pose[2]
        c, s = torch.cos(yaw), torch.sin(yaw)
        fwd = c * dx + s * dy
        lat = -s * dx + c * dy
        ca, sa = self._cos_alpha[:, None], self._sin_alpha[:, None]
        fwd_h = fwd * ca + lat * sa
        lat_h = -fwd * sa + lat * ca
        in_cone = (fwd_h > 0.05) & (lat_h.abs() < self.r_car) & (self._pts_mask > 0)
        hit = in_cone.any(1)
        clearance = fwd_h.masked_fill(~in_cone, self.clearance_cap).amin(1).clamp(max=self.clearance_cap)
        # A measured corridor that already reaches the cap outranks an empty side.
        # Empty headings stay eligible only when every real return is well inside the cap.
        best_measured = torch.where(hit, clearance, torch.zeros_like(clearance)).amax()
        measured_far = best_measured + self.gap_slack >= self.clearance_cap
        eligible = torch.where(measured_far, hit, torch.ones_like(hit))
        level = torch.where(eligible, clearance, torch.zeros_like(clearance)).amax()
        near = eligible & (clearance + self.gap_slack >= level)
        prev = torch.empty_like(near)
        prev[0] = False
        prev[1:] = near[:-1]
        run_id = torch.cumsum((near & ~prev).to(torch.int32), 0) * near.to(torch.int32)
        match = run_id == self._run_ids[:, None]
        width = match.sum(1)
        center = (match * self._alphas).sum(1) / width.clamp(min=1).to(self._alphas.dtype)
        score = width.to(center.dtype) - self.heading_bias * center.abs()
        # Small penalty for leaving the side already chosen, so two similar gaps don't chatter.
        score = score - (center * self._alpha_ema < 0).to(score.dtype) * 0.25
        score = torch.where(width > 0, score, torch.full_like(score, -1e9))
        # Aim at the near edge of the winning gap, not its center. A wide gap's
        # middle points across an S; the edge closer to the nose points into the mouth.
        best = score.argmax()
        in_run = match[best]
        idx = torch.arange(self.n_headings, device=self._alphas.device)
        left_i = torch.where(in_run, idx, torch.full_like(idx, self.n_headings)).amin().clamp(max=self.n_headings - 1)
        right_i = torch.where(in_run, idx, torch.full_like(idx, -1)).amax().clamp(min=0)
        left, right = self._alphas[left_i], self._alphas[right_i]
        inside = (left <= 0) & (right >= 0)
        take_left = left.abs() <= right.abs()
        near_i = torch.where(take_left, left_i, right_i)
        near = torch.where(take_left, left, right)
        margin = torch.atan(self.r_car / clearance[near_i].clamp(min=0.05))
        edged = torch.maximum(torch.minimum(near + torch.where(take_left, margin, -margin), right), left)
        alpha = torch.where((width[best] > 0) & ~inside, edged, torch.zeros((), device=self._alphas.device))
        self._alpha_ema.lerp_(alpha, self.gap_smooth)
        self._bearing.copy_(yaw + self._alpha_ema)

    def loss_batch(self, state, control, prev_delta):
        # Steering-rate is shared. Reactive mode tracks a speed and logs the gap
        # heading. Waypoint mode replaces that speed term with crosstrack error
        # and along-track progress. The gap heading is not part of either return;
        # it is logged for the reactive controller.
        steer_rate = (control[..., 1] - prev_delta).square() * self.heading_cost_weight
        a_y = control[..., 0].square() * torch.tan(control[..., 1]).abs() / self.wheelbase          # (K,T)
        cost_lat = torch.relu(a_y - self.a_max).square() * self.lateral_accel_weight
        self.lat_cost = cost_lat.mean()
        self.heading_cost = steer_rate.mean()
        if self.mode == "waypoint":
            return self.waypoint_tracking_cost(state, control) + steer_rate
        v = control[..., 0]
        progress = (v - self.v_desired)**2 * self.progress_weight
        yaw_err = torch.atan2(torch.sin(state[..., 2] - self._bearing), torch.cos(state[..., 2] - self._bearing))
        clearance_heading = yaw_err.square() * self.clearance_heading_weight * self._heading_mask
        self.progress_cost = progress.mean()
        self.clearance_heading_cost = clearance_heading.mean()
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
        pose = torch.tensor(self.state, dtype=torch.float32, device=self.device)
        if self.mode == "waypoint":
            self.update_track_reference(pose)
        else:
            self.update_clearance_bearing(pose)
        if self._graph is None:
            nominal = self.control(self.state, self.ctrl_seq)
        else:
            self._state_in.copy_(pose)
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
        s_m = float(self._s_ref.item()) if self.mode == "waypoint" else 0.0
        self.logging.append((v, delta, self.ess.item(), self.lat_cost.item(), self.progress_cost.item(), self.heading_cost.item(), self.lidar_costs.item(), self.clearance_heading_cost.item(), self._alpha_ema.item(), self._cte_ref, s_m, end_time))
        if self.mode == "waypoint":
            print(f"Control time: {end_time - start_time}, ESS: {self.ess}, self.u: {self.u}, cte_m: {self._cte_ref:.3f}, s_m: {s_m:.2f}")
        else:
            print(f"Control time: {end_time - start_time}, ESS: {self.ess}, self.u: {self.u}, gap_deg: {self._alpha_ema.item() * 57.3:.0f}")
        # print(f"lat_cost: {self.lat_cost}, progress_cost: {self.progress_cost}, heading_cost: {self.heading_cost}, lidar_costs: {self.lidar_costs}")
        return v, delta
