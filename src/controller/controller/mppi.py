from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import numpy as np
import rclpy
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
import time
def rad2deg(rad):
    return rad*180.0/np.pi


class MPPI:

    def __init__(self):
        # kinematics model
        self.state = np.array([0, 0, 0]) # x, y, theta, v
        self.u = np.array([0, 0]) # v, steer
        self.dt = 0.01 # 100Hz
        self.odom = None

        # control optimization:
        self.num_iters = 2
        self.num_samples = 25
        self.horizon = 32
        self.ctrl_seq = np.zeros((self.horizon, 2)) # should be horizon x 2?
        self.temp = 0.1
        self.std = np.array([[0.05, 0],
                            [0, 0.01]]) # higher std means higher variation, maybe less optimal but more exploratory
        self.v_lim = 2.0
        self.delta_lim = np.pi/3
        self.beta = 0.8

        # cost func weights:
        self.heading_cost_weight = 5.0
        self.v_cost_weight = 5.0
        self.goal_weight = 10.0
        self.cte_weight = 15.0


        # temp var:
        self.goal = np.array([25, 0, 0])
        self.sgn = 1
        self.u_ctr = 0
        self.max_x_err = 0.0
        self.max_y_err = 0.0
        self.max_th_err = 0.0


    def update_state(self, state, u):
        dx = u[0]*np.cos(state[2]) * self.dt
        dy = u[0]*np.sin(state[2]) * self.dt
        dtheta = u[0]*np.tan(u[1])/0.33 * self.dt # 0.33m is the wheelbase L
        # EULER FOR NOW, TRY RK4 LATER
        next_state = [state[0] + dx, state[1] + dy, state[2]+dtheta]
        # print(f"In: {state}, {u}")
        # print(f"Update: {next_state}")
        return next_state

    def set_odom(self, odom):
        self.odom = odom
        self.state = self.update_state(self.state, self.u)
        odom_state = self.compare_odoms() # DO NOT DO THIS IN REAL
        # self.state = odom_state

    def compare_odoms(self):
        r = R.from_quat([self.odom.pose.pose.orientation.x,
                        self.odom.pose.pose.orientation.y,
                        self.odom.pose.pose.orientation.z,
                        self.odom.pose.pose.orientation.w])
        rpy = r.as_euler('xyz', degrees=False)
        odom_state = [self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, rpy[2]]
        x_err = odom_state[0] - self.state[0]
        y_err = odom_state[1] - self.state[1]
        th_err = rad2deg(odom_state[2] - self.state[2])
        if x_err > self.max_x_err:
            self.max_x_err = x_err
        if y_err > self.max_y_err:
            self.max_y_err = y_err
        if th_err > self.max_th_err:
            self.max_th_err = th_err
        # print(f"X err: {odom_state[0]}, {self.state[0]}")
        # print(f"Odom: {odom_state[0]}, {odom_state[1]}")
        return odom_state

    def cost(self, state, input):
        pass

    def control(self, state, ctrl_seq):
        start_time = time.perf_counter()
        ctrl_out = np.zeros_like(ctrl_seq)
        for i in range(self.num_iters):
            j_sample = np.zeros(self.num_samples)
            ctrl_noise = np.random.multivariate_normal(np.zeros(2), self.std, size = (self.num_samples, self.horizon)) # create a set of optimization noise for control horizon per sample
            ctrl_samples = self.create_control_samples(ctrl_seq, ctrl_noise)
            for m in range(self.num_samples):
                j_m = 0.0
                curr_state = state
                for t in range(self.horizon):
                    u_t = ctrl_samples[m, t]
                    curr_state = self.update_state(curr_state, u_t)
                    prev_delta = self.u[1]
                    if t != 0:
                        prev_delta = ctrl_samples[m, t-1][1]
                    l_m_t = self.loss(curr_state, u_t, prev_delta)
                    j_m += l_m_t
                j_m += self.terminal_loss(curr_state)
                j_sample[m] = j_m
            rho = np.min(j_sample)
            denom = np.sum(np.exp(-(j_sample - rho)/self.temp))
            omegas = np.exp(-(j_sample - rho) / self.temp) / denom
            for t in range(self.horizon):
                ctrl_out[t] = ctrl_seq[t] + np.sum(omegas[:, None]*ctrl_noise[:, t], axis=0)
            ctrl_out[:, 0] = np.clip(ctrl_out[:, 0], 0.0, self.v_lim)
            ctrl_out[:, 1] = np.clip(ctrl_out[:, 1], -self.delta_lim, self.delta_lim)
        print(f"iter time: {time.perf_counter() - start_time}")
        return ctrl_out
                
    def create_control_samples(self, ctrl_seq, ctrl_noise):
        ctrl_samples = np.empty_like(ctrl_noise) # the control noise already has the right shape (sample, horizon, input)
        ctrl_samples[:, 0] = ctrl_seq[0] + ctrl_noise[:, 0]
        ctrl_samples[:, 0, 0] = np.clip(ctrl_samples[:, 0, 0], 0.0, self.v_lim)
        ctrl_samples[:, 0, 1] = np.clip(ctrl_samples[:, 0, 1], -self.delta_lim, self.delta_lim)
        for i in range(1, self.horizon):
            # if i wanted beta smoothing, add it here!
            noised = ctrl_seq[i] + ctrl_noise[:, i]
            ctrl_samples[:, i] = self.beta * noised  + (1.0 - self.beta) * ctrl_samples[:, i - 1] # beta determines the interpolation between the desired / prev control sequence for better continuity
            ctrl_samples[:, i, 0] = np.clip(ctrl_samples[:, i, 0], 0.0, self.v_lim)
            ctrl_samples[:, i, 1] = np.clip(ctrl_samples[:, i, 1], -self.delta_lim, self.delta_lim)
        return ctrl_samples

    def loss(self, state, u, prev_delta):
        # for now simple goal
        # in future considering:
        #   obstacle avoidance from lidar / map?
        #   waypoint tracking using crosstrack error / perpendicular error as well as time progress perhaps
        #   consider options such as using an optimized racing line generator which can have desired velocity, then do v_ref and position loss
        #   try to keep as simple as possible, maybe heading minimization in addition to it
        heading_cost = (u[1]-prev_delta)**2 * self.heading_cost_weight

        goal = self.goal
        goal_vec = np.array([goal[0] - self.state[0], goal[1]-self.state[1]])
        total_dist = np.linalg.norm(goal_vec)
        cte = np.abs((self.state[0]-goal[0])*(state[1]-goal[1])-(self.state[1]-goal[1])*(state[0]-goal[0]))/total_dist * self.cte_weight
        goal_dist = np.linalg.norm(state - self.goal) * self.goal_weight # in the future this goal will be selected from a set of waypoints
        return goal_dist + heading_cost + cte 

    
    def terminal_loss(self, state):
        # terminal loss can just be dist from goal for now, in the future it will be a little trickier...
        return np.linalg.norm(state - self.goal)
        
    def execute(self):
        self.ctrl_seq = self.control(self.state, self.ctrl_seq)
        self.u = self.ctrl_seq[0]
        # print(f"Ctrl out: {self.u}")
        if self.odom is not None and np.abs(self.odom.pose.pose.position.x - self.goal[0]) < 0.2:
            print("at goal")
        return self.u[0], self.u[1]

    def max_errs(self):
        return self.max_x_err, self.max_y_err, self.max_th_err
    
    def reset_state(self, state):
        self.state = state


