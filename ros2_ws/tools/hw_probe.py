"""Checks hw_adapter while a robot bag plays its TF (run by ros_test.sh).

- /car0/odom must follow the bag's SLAM pose: the slow_drive bag drives ~0.32 m forward
  and back, so x must reach > 0.25 m and the estimated speed must peak near 0.08 m/s.
- DriveCmd on /car0/cmd must come out on /controller/cmd_vel, clamped to v_cap; after
  commands stop it must fall to zero (watchdog), and an e-stop must latch zero.
"""

import sys
import time

import rclpy
from coord_msgs.msg import DriveCmd
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool

from coord_core.config import load_params

V_CAP = load_params().vehicle.v_max          # hw_adapter's default v_cap


class Probe(Node):
    def __init__(self):
        super().__init__("hw_probe")
        self.xs, self.vs, self.twists = [], [], []
        self.create_subscription(Odometry, "/car0/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, "/controller/cmd_vel",
                                 lambda m: self.twists.append((time.monotonic(), m.linear.x)), 10)
        self.cmd = self.create_publisher(DriveCmd, "/car0/cmd", 1)
        self.estop = self.create_publisher(Bool, "/car0/estop", 1)

    def on_odom(self, m):
        self.xs.append(m.pose.pose.position.x)
        self.vs.append(m.twist.twist.linear.x)


def spin_for(node, seconds, every=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if every:
            every()
        rclpy.spin_once(node, timeout_sec=0.02)


def main():
    rclpy.init()
    n = Probe()
    fails = []
    spin_for(n, 4.0, lambda: n.cmd.publish(DriveCmd(speed=2.0, lateral_speed=0.0, yaw_rate=0.0)))
    sent = [v for _, v in n.twists[-20:]]
    if not sent or max(sent) > V_CAP + 1e-9 or max(sent) < V_CAP - 0.01:
        fails.append(f"cmd not clamped to v_cap={V_CAP}: {sent[-5:]}")
    spin_for(n, 1.0)                                       # no commands -> watchdog
    if any(abs(v) > 1e-9 for t, v in n.twists if t > time.monotonic() - 0.4):
        fails.append("watchdog did not zero the output")
    n.estop.publish(Bool(data=True))
    spin_for(n, 2.0, lambda: n.cmd.publish(DriveCmd(speed=0.3)))
    if any(abs(v) > 1e-9 for t, v in n.twists if t > time.monotonic() - 1.0):
        fails.append("e-stop did not latch zero")
    spin_for(n, 40.0)                                      # rest of the bag
    if not n.xs:
        fails.append("no /car0/odom from TF")
    else:
        print(f"odom msgs={len(n.xs)} x range=[{min(n.xs):.3f}, {max(n.xs):.3f}] m "
              f"v range=[{min(n.vs):+.3f}, {max(n.vs):+.3f}] m/s")
        if max(n.xs) < 0.25:
            fails.append(f"pose never reached the forward leg (max x {max(n.xs):.3f})")
        if not 0.05 < max(n.vs) < 0.12:
            fails.append(f"speed estimate off (max {max(n.vs):.3f}, expected ~0.08)")
    print("hw_probe:", "FAILED " + "; ".join(fails) if fails else "ok")
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
