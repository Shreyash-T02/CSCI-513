"""sim_env: a lightweight ROS 2 world for N cars (stand-in for Isaac in tests and demos).

    ros2 run coord_ros sim_env --ros-args -p scenario:=intersection_4

Each car behaves like the JetAuto on /controller/cmd_vel: it tracks the commanded speed
setpoint `speed` after the actuation delay t_act, along its lane. The node publishes
/carK/odom (pose + speed) at `odom_rate_hz` and keeps the ground truth that agents never
see: pairwise gaps, footprints inside each region and finish times. When every car has
finished, or at `timeout_s`, it logs one line `SIM_DONE {json}` and exits.
"""

from __future__ import annotations

import json
import math
from collections import deque

import rclpy
from coord_msgs.msg import DriveCmd
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from coord_core.config import load_params
from coord_ros.bridge import quat_of_yaw
from fastsim.scenarios import load_scenario


class SimEnv(Node):
    def __init__(self):
        super().__init__("sim_env")
        scenario = self.declare_parameter("scenario", "intersection_4").value
        params_file = self.declare_parameter("params_file", "").value
        self.rate = self.declare_parameter("rate_hz", 100.0).value
        odom_rate = self.declare_parameter("odom_rate_hz", 30.0).value
        self.timeout = self.declare_parameter("timeout_s", 90.0).value
        self.p = load_params(params_file or None)
        self.sc = load_scenario(scenario)
        self.cars = {c.id: {"path": self.sc.paths[c.path], "s": c.s0, "v": c.v0,
                            "queue": deque(), "finished": None} for c in self.sc.cars}
        self.pubs = {k: self.create_publisher(Odometry, f"/car{k}/odom", qos_profile_sensor_data)
                     for k in self.cars}
        for k in self.cars:
            self.create_subscription(DriveCmd, f"/car{k}/cmd",
                                     lambda m, k=k: self.on_cmd(k, m), 1)
        self.t0 = self.now()
        self.min_gap = math.inf
        self.max_inside = {r.id: 0 for r in self.sc.regions}
        self.done = False
        self.create_timer(1.0 / self.rate, self.step)
        self.create_timer(1.0 / odom_rate, self.publish_odom)
        self.get_logger().info(f"{scenario}: {len(self.cars)} cars, t_act={self.p.vehicle.t_act}s")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, k: int, m: DriveCmd) -> None:
        # The setpoint acts after the actuation delay, like the measured robot response.
        self.cars[k]["queue"].append((self.now() + self.p.vehicle.t_act, float(m.speed)))

    def step(self) -> None:
        if self.done:
            return
        t, dt, v_max = self.now(), 1.0 / self.rate, self.p.vehicle.v_max
        for k, c in self.cars.items():
            while c["queue"] and c["queue"][0][0] <= t:
                c["v"] = min(max(c["queue"].popleft()[1], 0.0), v_max)
            if c["finished"] is None:
                c["s"] += c["v"] * dt
                if c["s"] >= c["path"].length:
                    c["finished"] = t - self.t0
        active = {k: c["path"].pos(c["s"]) for k, c in self.cars.items() if c["finished"] is None}
        ids = sorted(active)
        for i in range(len(ids)):
            for j in range(i + 1, len(ids)):
                self.min_gap = min(self.min_gap, math.dist(active[ids[i]], active[ids[j]]))
        r = self.p.vehicle.radius
        for reg in self.sc.regions:
            inside = sum(1 for k, c in self.cars.items() if c["finished"] is None
                         and reg.crosses(c["path"].id)
                         and reg.s_enter(c["path"].id) < c["s"] + r
                         and c["s"] - r < reg.s_exit(c["path"].id))
            self.max_inside[reg.id] = max(self.max_inside[reg.id], inside)
        all_done = all(c["finished"] is not None for c in self.cars.values())
        if all_done or t - self.t0 > self.timeout:
            self.done = True
            summary = {"all_finished": all_done,
                       "finish_s": {k: (None if c["finished"] is None else round(c["finished"], 2))
                                    for k, c in self.cars.items()},
                       "min_gap_m": round(self.min_gap, 3),
                       "collision": self.min_gap < 2 * r,
                       "max_cars_inside_region": self.max_inside}
            self.get_logger().info("SIM_DONE " + json.dumps(summary))
            raise SystemExit(0)

    def publish_odom(self) -> None:
        stamp = self.get_clock().now().to_msg()
        for k, c in self.cars.items():
            x, y = c["path"].pos(c["s"])
            yaw = c["path"].heading(c["s"])
            m = Odometry()
            m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, "world", f"car{k}"
            m.pose.pose.position.x, m.pose.pose.position.y = x, y
            q = m.pose.pose.orientation
            q.x, q.y, q.z, q.w = quat_of_yaw(yaw)
            m.twist.twist.linear.x = c["v"]
            self.pubs[k].publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = SimEnv()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
