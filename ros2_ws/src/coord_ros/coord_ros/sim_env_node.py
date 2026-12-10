"""sim_env: a lightweight ROS 2 world for N cars (stand-in for Isaac in tests and demos).

    ros2 run coord_ros sim_env --ros-args -p scenario:=intersection_4

Each car behaves like the JetAuto on /controller/cmd_vel: it tracks the commanded speed
setpoint `speed` after the actuation delay t_act, along its lane. The node publishes
/carK/odom (pose + speed) at `odom_rate_hz` and keeps the ground truth that agents never
see: pairwise gaps, footprints inside each region and finish times. When every car has
finished, or at `timeout_s`, it logs one line `SIM_DONE {json}` and exits.

It is also the clock: it publishes /clock from the monotonic clock and runs its own timers
on a steady clock, and the launch file starts every other node with use_sim_time. The run
is then immune to wall-clock steps (seen on Docker Desktop's VM), as Isaac runs will be.

Hardware in the loop: cars listed in `real_cars` are not simulated. Their pose comes from
/carK/odom (published by hw_adapter for the real robot) and they still count in the ground
truth, so a real car and simulated ghosts are checked together. HIL runs on wall time
(chrony-synced), so `publish_clock` is false there. Start gate: the ghosts hold still and
the run clock does not start until every real car has reported its pose, so start this
side first and the robot second.
"""

from __future__ import annotations

import json
import math
import time
from collections import deque

import rclpy
from coord_msgs.msg import DriveCmd
from builtin_interfaces.msg import Time as TimeMsg
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock as ClockMsg

from coord_core.config import load_params
from coord_ros.bridge import LaneTracker, quat_of_yaw, yaw_of_quat
from fastsim.scenarios import load_scenario


class SimEnv(Node):
    def __init__(self):
        super().__init__("sim_env")
        scenario = self.declare_parameter("scenario", "intersection_4").value
        params_file = self.declare_parameter("params_file", "").value
        self.rate = self.declare_parameter("rate_hz", 200.0).value
        odom_rate = self.declare_parameter("odom_rate_hz", 30.0).value
        self.timeout = self.declare_parameter("timeout_s", 90.0).value
        real = {k for k in self.declare_parameter("real_cars", [-1]).value if k >= 0}
        self.publish_clock = self.declare_parameter("publish_clock", True).value
        self.p = load_params(params_file or None)
        self.sc = load_scenario(scenario)
        self.cars = {c.id: {"path": self.sc.paths[c.path], "s": c.s0, "v": c.v0,
                            "queue": deque(), "finished": None, "real": c.id in real,
                            "xy": None} for c in self.sc.cars}
        self.pubs = {}
        for k, c in self.cars.items():
            if c["real"]:
                tracker = LaneTracker(c["path"])
                self.create_subscription(Odometry, f"/car{k}/odom",
                                         lambda m, k=k, tr=tracker: self.on_real_odom(k, tr, m),
                                         qos_profile_sensor_data)
            else:
                self.pubs[k] = self.create_publisher(Odometry, f"/car{k}/odom",
                                                     qos_profile_sensor_data)
                self.create_subscription(DriveCmd, f"/car{k}/cmd",
                                         lambda m, k=k: self.on_cmd(k, m), 1)
        self.t0 = self.t_launch = self.now()
        self.waiting = any(c["real"] for c in self.cars.values())
        self.min_gap = math.inf
        self.max_inside = {r.id: 0 for r in self.sc.regions}
        self.done = False
        self.pub_clock = self.create_publisher(ClockMsg, "/clock", 10)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / self.rate, self.step, clock=steady)
        self.create_timer(1.0 / odom_rate, self.publish_odom, clock=steady)
        self.get_logger().info(f"{scenario}: {len(self.cars)} cars ({sorted(real)} real), "
                               f"t_act={self.p.vehicle.t_act}s, /clock={self.publish_clock}")

    def now(self) -> float:
        # The world's physics runs on the monotonic clock, so a wall-clock step cannot
        # freeze or replay the actuation queue. Odometry stamps still use ROS time.
        return time.monotonic()

    def on_cmd(self, k: int, m: DriveCmd) -> None:
        # The setpoint acts after the actuation delay, like the measured robot response.
        self.cars[k]["queue"].append((self.now() + self.p.vehicle.t_act, float(m.speed)))

    def on_real_odom(self, k: int, tracker: LaneTracker, m: Odometry) -> None:
        q = m.pose.pose.orientation
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        c = self.cars[k]
        c["xy"] = (x, y)
        c["s"] = tracker.locate(x, y, yaw_of_quat(q.x, q.y, q.z, q.w))[0]
        c["v"] = m.twist.twist.linear.x

    def position(self, c) -> tuple[float, float] | None:
        return c["xy"] if c["real"] else c["path"].pos(c["s"])

    def step(self) -> None:
        if self.done:
            return
        if self.publish_clock:
            self.pub_clock.publish(ClockMsg(clock=self.stamp()))
        t, dt, v_max = self.now(), 1.0 / self.rate, self.p.vehicle.v_max
        if self.waiting:                             # start gate: wait for the real cars
            if all(c["xy"] is not None for c in self.cars.values() if c["real"]):
                self.waiting, self.t0 = False, t
                self.get_logger().info("real cars reported their pose: run starts")
            elif t - self.t_launch > self.timeout:
                self.get_logger().info("SIM_DONE " + json.dumps(
                    {"all_finished": False, "error": "no pose from the real cars"}))
                raise SystemExit(0)
            else:
                for c in self.cars.values():
                    c["queue"].clear()               # ghosts hold still until the start
                return
        for k, c in self.cars.items():
            if c["real"]:
                if c["finished"] is None and c["s"] >= c["path"].length:
                    c["finished"] = t - self.t0
                continue
            while c["queue"] and c["queue"][0][0] <= t:
                c["v"] = min(max(c["queue"].popleft()[1], 0.0), v_max)
            if c["finished"] is None:
                c["s"] += c["v"] * dt
                if c["s"] >= c["path"].length:
                    c["finished"] = t - self.t0
        active = {k: self.position(c) for k, c in self.cars.items()
                  if c["finished"] is None and self.position(c) is not None}
        ids = sorted(active)
        for i in range(len(ids)):
            for j in range(i + 1, len(ids)):
                self.min_gap = min(self.min_gap, math.dist(active[ids[i]], active[ids[j]]))
        r = self.p.vehicle.radius
        for reg in self.sc.regions:
            inside = sum(1 for k, c in self.cars.items() if c["finished"] is None
                         and (not c["real"] or c["xy"] is not None)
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

    def stamp(self) -> TimeMsg:
        if not self.publish_clock:                   # HIL: everyone is on wall time
            return self.get_clock().now().to_msg()
        t = self.now()
        return TimeMsg(sec=int(t), nanosec=int((t - int(t)) * 1e9))

    def publish_odom(self) -> None:
        stamp = self.stamp()
        for k, c in self.cars.items():
            if c["real"]:
                continue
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
