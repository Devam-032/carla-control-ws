#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import numpy as np
import csv
import os
import time

from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String
from carla_msgs.msg import CarlaEgoVehicleControl
from carla_control_interfaces.srv import GenerateTrajectory
from tf_transformations import euler_from_quaternion
from control.matlab import dare

from carla_control.command_interface import parse_command
from carla_control.feedforward import feedforward_steer


def wrap_angle(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ==================================================
# Local curvature from x–y geometry (RIGHT-HANDED)
# ==================================================
def local_curvature_xy(p_prev, p_curr, p_next):
    x1, y1 = p_prev
    x2, y2 = p_curr
    x3, y3 = p_next

    a = np.hypot(x2 - x1, y2 - y1)
    b = np.hypot(x3 - x2, y3 - y2)
    c = np.hypot(x3 - x1, y3 - y1)

    if a * b * c < 1e-6:
        return 0.0

    area2 = (
        (x2 - x1) * (y3 - y1) -
        (y2 - y1) * (x3 - x1)
    )

    return 2.0 * area2 / (a * b * c)


class RoarLQRController(Node):

    def __init__(self):
        super().__init__('roar_lqr_controller')

        # ==================================================
        # Parameters
        # ==================================================
        self.declare_parameter("trajectory_type", "straight")
        self.declare_parameter("waypoint_spacing", 0.2)
        self.declare_parameter("total_length", 100.0)
        self.declare_parameter("turn_radius", 10.0)
        self.declare_parameter("v_ref", 4.0)
        self.declare_parameter("wait_for_command", False)
        # "service": fixed synthetic trajectory from /generate_trajectory
        # "road":    live lane-following path from the road_reference node
        self.declare_parameter("reference_source", "service")

        self.reference_source = self.get_parameter("reference_source").value
        self.trajectory_type = self.get_parameter("trajectory_type").value
        self.waypoint_spacing = self.get_parameter("waypoint_spacing").value
        self.total_length = self.get_parameter("total_length").value
        self.turn_radius = self.get_parameter("turn_radius").value
        self.v_ref = self.get_parameter("v_ref").value

        # Command mode: idle until a 'go' arrives on ~/command
        self.command_mode = self.get_parameter("wait_for_command").value
        self.armed = not self.command_mode

        # ==================================================
        # Vehicle parameters
        # ==================================================
        self.m  = 1845.0
        self.Iz = 1388.0
        self.lf = 1.657
        self.lr = 1.348
        self.Cf = 80000.0
        self.Cr = 80000.0

        # ==================================================
        # Timing
        # ==================================================
        self.dt = 0.03333

        # ==================================================
        # LQR cost
        # ==================================================
        self.Q = np.diag([15.0, 0.0, 280.0, 0])
        self.R = np.array([[1e2]])

        # Share of the feedforward angle added to the steer command, tuned by hand.
        # 0.272 gives the same command at 8 m/s as the runs in results/.
        self.ff_gain = 0.272

        self.K = None
        self.last_speed = None

        # ==================================================
        # Low-speed gating
        # ==================================================
        self.v_min_lqr = 3.0
        self.lqr_active = False

        # ==================================================
        # Goal / shutdown logic
        # ==================================================
        self.goal_tol = 1.5
        self.control_active = True

        # ==================================================
        # State
        # ==================================================
        self.ego_pose = None
        self.vx = 0.0
        self.vy = 0.0
        self.r  = 0.0

        self.traj_local = None
        self.traj_world = None
        self.traj_received = False
        self.initialized = False

        # ==================================================
        # Logging
        # ==================================================
        self.log_dir = os.path.expanduser("~/roar_lqr_logs")
        os.makedirs(self.log_dir, exist_ok=True)

        self.log = None
        self.control_timer = None
        if not self.command_mode:
            self.open_log("")

        # ==================================================
        # ROS interfaces
        # ==================================================
        self.ctrl_pub = self.create_publisher(
            CarlaEgoVehicleControl,
            "/carla/ego_vehicle/vehicle_control_cmd",
            10
        )

        self.create_subscription(
            Odometry,
            "/carla/ego_vehicle/odometry",
            self.odom_cb,
            10
        )

        self.traj_client = self.create_client(
            GenerateTrajectory,
            "/generate_trajectory"
        )

        self.create_subscription(String, "~/command", self.command_cb, 10)

        if self.reference_source == "road":
            self.create_subscription(
                Path,
                "/carla/ego_vehicle/road_reference",
                self.road_path_cb,
                10
            )

        self.create_timer(0.5, self.request_trajectory)

        self.get_logger().info("ROAR Dynamic Bicycle LQR started")
        if self.command_mode:
            self.get_logger().info(
                f"Waiting for commands on {self.resolve_topic_name('~/command')}"
            )

    # ==================================================
    # Logging
    # ==================================================
    def open_log(self, prefix):
        """prefix '' keeps the original ego_path.csv name."""
        if self.log is not None:
            self.log.close()

        self.log = open(os.path.join(self.log_dir, f"{prefix}ego_path.csv"), "w", newline="")
        self.writer = csv.writer(self.log)
        self.writer.writerow([
            "time", "x", "y", "ref_x", "ref_y",
            "ey", "epsi", "vy", "r", "steer",
            "delta_ff", "delta_fb"
        ])

    # ==================================================
    # On-the-fly commands
    # ==================================================
    def command_cb(self, msg):
        try:
            verb, updates = parse_command(msg.data)
        except ValueError as e:
            self.get_logger().warn(f"Bad command '{msg.data}': {e}")
            return

        for attr, val in updates.items():
            setattr(self, attr, val)

        if verb == "stop":
            self.halt()
            self.get_logger().info("STOP: braking, waiting for next 'go'")

        elif verb == "speed":
            self.get_logger().info(f"v_ref -> {self.v_ref:.2f} m/s")

        elif verb == "go":
            self.halt()
            # Fresh log per run so runs never overwrite each other
            self.open_log(time.strftime("run_%Y%m%d_%H%M%S_"))
            self.control_active = True
            self.armed = True
            self.get_logger().info(
                f"GO: {self.reference_source}/{self.trajectory_type} | L={self.total_length} "
                f"R={self.turn_radius} v_ref={self.v_ref} ds={self.waypoint_spacing}"
            )

    def halt(self):
        """Stop tracking, drop the current trajectory and brake."""
        if self.control_timer is not None:
            self.control_timer.cancel()
            self.control_timer = None
        self.armed = False
        self.traj_received = False
        self.initialized = False
        self.traj_world = None
        cmd = CarlaEgoVehicleControl()
        cmd.steer = 0.0
        cmd.throttle = 0.0
        cmd.brake = 1.0
        self.ctrl_pub.publish(cmd)

    # ==================================================
    # Trajectory
    # ==================================================
    def request_trajectory(self):
        if (self.traj_received or not self.armed or self.reference_source == "road"
                or not self.traj_client.service_is_ready()):
            return

        req = GenerateTrajectory.Request()
        req.trajectory_type = self.trajectory_type
        req.waypoint_spacing = self.waypoint_spacing
        req.total_length = self.total_length
        req.turn_radius = self.turn_radius

        future = self.traj_client.call_async(req)
        future.add_done_callback(self.on_traj)

    def on_traj(self, future):
        resp = future.result()
        if resp is None or not self.armed:
            return

        self.traj_local = np.column_stack((resp.x, resp.y, resp.yaw, resp.kappa))
        self.traj_received = True
        self.get_logger().info(f"Trajectory received ({len(self.traj_local)} points)")

    def road_path_cb(self, msg):
        """Live road reference, already in the world frame."""
        if not self.armed or len(msg.poses) < 3:
            return

        pts = []
        for ps in msg.poses:
            q = ps.pose.orientation
            _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
            pts.append((ps.pose.position.x, ps.pose.position.y, yaw))
        self.traj_world = np.array(pts)

        if not self.initialized:
            self.control_timer = self.create_timer(self.dt, self.control_loop)
            self.initialized = True
            self.get_logger().info("Controller initialized (road reference)")

    def build_world_traj(self):
        x0, y0, yaw0 = self.ego_pose
        R = np.array([
            [np.cos(yaw0), -np.sin(yaw0)],
            [np.sin(yaw0),  np.cos(yaw0)]
        ])
        xy = (R @ self.traj_local[:, :2].T).T
        xy[:, 0] += x0
        xy[:, 1] += y0
        yaw = wrap_angle(self.traj_local[:, 2] + yaw0)
        self.traj_world = np.column_stack((xy, yaw))

    # ==================================================
    # Odometry
    # ==================================================
    def odom_cb(self, msg):
        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])

        self.ego_pose = (pos.x, pos.y, yaw)
        self.vx = msg.twist.twist.linear.x
        self.vy = msg.twist.twist.linear.y
        self.r  = msg.twist.twist.angular.z

        if self.traj_received and not self.initialized:
            self.build_world_traj()
            self.control_timer = self.create_timer(self.dt, self.control_loop)
            self.initialized = True

    # ==================================================
    # LQR gain
    # ==================================================
    def compute_lqr(self, vx):
        if vx < self.v_min_lqr:
            return

        if self.last_speed is not None and abs(vx - self.last_speed) < 0.5:
            return

        m, Iz, lf, lr, Cf, Cr = self.m, self.Iz, self.lf, self.lr, self.Cf, self.Cr

        A = np.array([
            [0, 1, vx, 0],
            [0, -(2*(Cf+Cr))/(m*vx), 0,
             -(vx + (2*(Cf*lf-Cr*lr))/(m*vx))],
            [0, 0, 0, 1],
            [0, -(2*(Cf*lf-Cr*lr))/(Iz*vx), 0,
             -(2*(Cf*lf**2+Cr*lr**2))/(Iz*vx)]
        ])

        B = np.array([
            [0],
            [2*Cf/m],
            [0],
            [2*Cf*lf/Iz]
        ])

        Ad = np.eye(4) + self.dt * A
        Bd = self.dt * B

        P, _, _ = dare(Ad, Bd, self.Q, self.R)
        self.K = np.linalg.inv(self.R + Bd.T @ P @ Bd) @ (Bd.T @ P @ Ad)

        self.last_speed = vx
        self.lqr_active = True

    # ==================================================
    # Control loop
    # ==================================================
    def control_loop(self):
        if self.ego_pose is None or not self.control_active or self.traj_world is None:
            return

        self.compute_lqr(self.vx)

        x, y, yaw = self.ego_pose

        # Shutdown condition (a rolling road path has no fixed goal)
        if self.reference_source != "road" and self.check_goal_reached(x, y):
            cmd = CarlaEgoVehicleControl()
            cmd.steer = 0.0
            cmd.throttle = 0.0
            cmd.brake = 1.0
            self.ctrl_pub.publish(cmd)
            self.control_active = False
            self.log.flush()
            return

        d = np.hypot(self.traj_world[:, 0] - x,
                     self.traj_world[:, 1] - y)
        i = np.argmin(d)
        xr, yr, yawr = self.traj_world[i]

        epsi = wrap_angle(yaw - yawr)
        ey = -np.sin(yawr)*(x-xr) + np.cos(yawr)*(y-yr)

        i_prev = max(i - 1, 0)
        i_next = min(i + 1, len(self.traj_world) - 1)

        # --------------------------------------------------
        # Curvature: geometry → CARLA (LEFT-HANDED)
        # --------------------------------------------------
        kappa_geom = local_curvature_xy(
            self.traj_world[i_prev, :2],
            self.traj_world[i,      :2],
            self.traj_world[i_next, :2]
        )

        kappa = -kappa_geom   # <<< CARLA correction

        if self.vx >= self.v_min_lqr:
            delta_ff = feedforward_steer(
                self.vx, kappa, self.m, self.lf, self.lr, self.Cf, self.Cr
            )
        else:
            delta_ff = 0.0

        if not self.lqr_active:
            delta_fb = 0.0
            steer = 0.0
        else:
            x_state = np.array([[ey],
                                [self.vy],
                                [epsi],
                                [self.r]])
            delta_fb = -float(self.K @ x_state)
            steer = (delta_ff*self.ff_gain - delta_fb)
            steer = np.clip(steer, -1.0, 1.0)

        throttle = 0.6 if self.vx < 0.3 else np.clip(0.4 * (self.v_ref - self.vx), 0.0, 0.8)

        cmd = CarlaEgoVehicleControl()
        cmd.steer = steer
        cmd.throttle = throttle
        cmd.brake = 0.0
        self.ctrl_pub.publish(cmd)

        self.writer.writerow([
            time.time(), x, y, xr, yr,
            ey, epsi, self.vy, self.r,
            steer, delta_ff, delta_fb
        ])

    def check_goal_reached(self, x, y):
        xf, yf, yawf = self.traj_world[-1]
        dist = np.hypot(x - xf, y - yf)
        if dist > self.goal_tol:
            return False
        path_dir = np.array([np.cos(yawf), np.sin(yawf)])
        veh_vec  = np.array([x - xf, y - yf])
        return np.dot(veh_vec, path_dir) > 0.0


def main():
    rclpy.init()
    node = RoarLQRController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
