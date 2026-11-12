"""fake_robot: stands in for the JetAuto + ros1_relay + slam_toolbox when testing HIL code.

    ros2 run coord_ros fake_robot

Only for testing hil.launch.py without the robot. It behaves like the measured robot
(docs/HW_MEASUREMENTS.md, Nov 8):
- takes geometry_msgs/Twist on /controller/cmd_vel (holonomic: linear.x, linear.y, angular.z);
- responds after a dead time (0.16 s) plus a first-order lag (0.12 s), so half of a speed
  change arrives after ~0.24 s, as in the speed test;
- stops after 0.5 s without a command, like ros1_relay.py;
- publishes TF map -> odom -> base_footprint at 30 Hz with the robot starting at the map
  origin facing +x, and a small SLAM correction jump in map -> odom every few seconds.
"""

from __future__ import annotations

import math
import time
from collections import deque

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from coord_ros.bridge import quat_of_yaw


class FakeRobot(Node):
    def __init__(self):
        super().__init__("fake_robot")
        self.dead = self.declare_parameter("dead_time_s", 0.16).value
        self.lag = self.declare_parameter("lag_s", 0.12).value
        self.timeout = self.declare_parameter("cmd_timeout_s", 0.5).value
        self.jump_m = self.declare_parameter("slam_jump_m", 0.02).value
        self.jump_every = self.declare_parameter("slam_jump_every_s", 4.0).value
        self.rate = 100.0
        self.x = self.y = self.yaw = 0.0
        self.v = [0.0, 0.0, 0.0]                   # body-frame vx, vy, wz actually driven
        self.queue: deque = deque()                 # (t_effective, (vx, vy, wz))
        self.target = (0.0, 0.0, 0.0)
        self.t_cmd = -math.inf
        self.map_dx = 0.0
        self.t0 = time.monotonic()
        self.next_jump = self.t0 + self.jump_every
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, "/controller/cmd_vel", self.on_cmd, 10)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / self.rate, self.step, clock=steady)
        self.create_timer(1.0 / 30.0, self.publish_tf, clock=steady)

    def on_cmd(self, m: Twist) -> None:
        now = time.monotonic()
        self.t_cmd = now
        self.queue.append((now + self.dead, (m.linear.x, m.linear.y, m.angular.z)))

    def step(self) -> None:
        now, dt = time.monotonic(), 1.0 / self.rate
        while self.queue and self.queue[0][0] <= now:
            self.target = self.queue.popleft()[1]
        if now - self.t_cmd > self.timeout:
            self.target = (0.0, 0.0, 0.0)           # relay stop when commands go quiet
        k = dt / (self.lag + dt)
        self.v = [v + k * (tgt - v) for v, tgt in zip(self.v, self.target)]
        vx, vy, wz = self.v
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (vx * c - vy * s) * dt
        self.y += (vx * s + vy * c) * dt
        self.yaw += wz * dt
        if self.jump_m and now >= self.next_jump:
            self.map_dx += self.jump_m * (1 if int(now) % 2 else -1)   # SLAM correction
            self.next_jump = now + self.jump_every

    def publish_tf(self) -> None:
        stamp = self.get_clock().now().to_msg()
        out = []
        for parent, child, x, y, yaw in (("map", "odom", self.map_dx, 0.0, 0.0),
                                         ("odom", "base_footprint", self.x, self.y, self.yaw)):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
            t.transform.translation.x, t.transform.translation.y = x, y
            q = t.transform.rotation
            q.x, q.y, q.z, q.w = quat_of_yaw(yaw)
            out.append(t)
        self.tf.sendTransform(out)


def main(args=None):
    rclpy.init(args=args)
    node = FakeRobot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
