#!/usr/bin/env python3
"""Exit 0 when one LaserScan arrives on TOPIC within WAIT seconds, else 1 (relay_slam.sh lidar watchdog).
The clock starts after the subscription exists, so a slow start on a busy Jetson is not counted
(`ros2 topic echo` took > 20 s to start at load 10 and flagged a working lidar, Nov 28).
Usage: lidar_first_scan.py TOPIC WAIT"""
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

topic, wait = sys.argv[1], float(sys.argv[2])
rclpy.init()
node = rclpy.create_node("lidar_first_scan")
got = []
node.create_subscription(LaserScan, topic, lambda m: got.append(1), qos_profile_sensor_data)
deadline = time.monotonic() + wait
while not got and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.2)
node.destroy_node()
rclpy.try_shutdown()
sys.exit(0 if got else 1)
