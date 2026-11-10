"""hw_adapter: the only code that knows the JetAuto's native topics (SCENARIO_HIL.md §6).

    ros2 run coord_ros hw_adapter --ros-args -p car_id:=0 -p map_x:=0.0 -p map_y:=0.0 -p map_yaw:=0.0

Measured from the Nov 3 bag (docs/HW_MEASUREMENTS.md):
- pose comes from TF map -> base_footprint (SLAM); /odom and /odom_raw only echo the
  command, so the speed is estimated from successive poses instead;
- the robot takes geometry_msgs/Twist on /controller/cmd_vel.

Publishes /car0/odom (world frame) for coord_agent and turns /car0/cmd (DriveCmd) into
Twist at `rate_hz`. Zero velocity is sent when commands go stale (`timeout_s`) or after
a latching e-stop on `estop_topic` (std_msgs/Bool, true = stop).
"""

from __future__ import annotations

import time

import rclpy
from coord_msgs.msg import DriveCmd
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from coord_core.config import load_params
from coord_ros.bridge import (DriveCommand, HwAdapterCore, VelocityEstimator, quat_of_yaw,
                              to_world, yaw_of_quat)


class HwAdapter(Node):
    def __init__(self):
        super().__init__("hw_adapter")
        self.car_id = self.declare_parameter("car_id", 0).value
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.base_frame = self.declare_parameter("base_frame", "base_footprint").value
        # Static world -> map transform from the frame calibration (SCENARIO_HIL.md §3).
        self.map_in_world = tuple(float(self.declare_parameter(k, 0.0).value)
                                  for k in ("map_x", "map_y", "map_yaw"))
        cmd_topic = self.declare_parameter("cmd_topic", "/controller/cmd_vel").value
        estop_topic = self.declare_parameter("estop_topic", "/car0/estop").value
        rate = self.declare_parameter("rate_hz", 20.0).value
        params_file = self.declare_parameter("params_file", "").value
        p = load_params(params_file or None)
        self.core = HwAdapterCore(
            v_max=self.declare_parameter("v_cap", p.vehicle.v_max).value,
            lateral_max=self.declare_parameter("lateral_max", 0.1).value,
            yaw_rate_max=self.declare_parameter("yaw_rate_max", 1.0).value,
            timeout=self.declare_parameter("timeout_s", 0.3).value,
            accel=p.vehicle.a_max, decel=p.vehicle.a_bound)
        self.vel = VelocityEstimator(window=0.2, a_max=2 * max(p.vehicle.a_max, p.vehicle.a_brake),
                                     jump=0.01)

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        ns = f"/car{self.car_id}"
        self.pub_odom = self.create_publisher(Odometry, f"{ns}/odom", qos_profile_sensor_data)
        self.pub_twist = self.create_publisher(Twist, cmd_topic, 1)
        self.create_subscription(DriveCmd, f"{ns}/cmd", self.on_cmd, 1)
        self.create_subscription(Bool, estop_topic, self.on_estop, 1)
        # Steady clock: a wall-clock step must never stall the command stream or the watchdog.
        self.create_timer(1.0 / rate, self.on_timer, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._last_stamp = None
        self.get_logger().info(f"{self.map_frame}->{self.base_frame} -> {ns}/odom; "
                               f"{ns}/cmd -> {cmd_topic}; v_cap={self.core.v_max}")

    def on_cmd(self, m: DriveCmd) -> None:
        self.core.on_cmd(time.monotonic(), DriveCommand(m.stamp, m.accel, m.speed, m.lateral_speed,
                                                  m.yaw_rate, m.steer))

    def on_estop(self, m: Bool) -> None:
        if m.data and not self.core.estop:
            self.get_logger().warn("E-STOP latched: sending zero velocity until restart")
        self.core.estop = self.core.estop or bool(m.data)

    def on_timer(self) -> None:
        try:
            tr = self.tf.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            tr = None
        if tr is not None and tr.header.stamp != self._last_stamp:
            self._last_stamp = tr.header.stamp
            t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            q = tr.transform.rotation
            x, y, yaw = to_world(tr.transform.translation.x, tr.transform.translation.y,
                                 yaw_of_quat(q.x, q.y, q.z, q.w), self.map_in_world)
            v = self.vel.update(t, x, y, yaw)
            m = Odometry()
            m.header.stamp, m.header.frame_id = tr.header.stamp, "world"
            m.child_frame_id = f"car{self.car_id}"
            m.pose.pose.position.x, m.pose.pose.position.y = x, y
            o = m.pose.pose.orientation
            o.x, o.y, o.z, o.w = quat_of_yaw(yaw)
            m.twist.twist.linear.x = v
            self.pub_odom.publish(m)
        # Watchdog and rate limit run on the monotonic clock: a wall-clock step (NTP,
        # chrony makestep, a VM resync) must never make a stale command look fresh.
        vx, vy, wz = self.core.output(time.monotonic())
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = vx, vy, wz
        self.pub_twist.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = HwAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # Never leave the robot moving: send one zero command on the way out.
        if rclpy.ok():
            node.pub_twist.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
