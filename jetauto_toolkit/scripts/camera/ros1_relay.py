#!/usr/bin/env python3
"""Use Hiwonder's ROS 1 stack from ROS 2: its lidar, IMU, battery and TF in, our drive commands out.

Hiwonder's stack on the robot's host owns the lidar and the motor board and restarts itself
when stopped, so our own drivers can't open those ports while it runs. This relay
republishes its sensors and TF (odom -> base_footprint from its EKF, plus the robot's fixed
frames) in ROS 2 with their original timestamps, and passes /controller/cmd_vel to its motor
node. Hiwonder's stack runs no SLAM, so map -> odom comes from slam_toolbox on our side
(relay_slam.sh).
Safety: its motor node keeps the last command, so after drive.timeout_s without a ROS 2
command (or on exit) the relay sends a stop. Settings: ros1_relay.yaml.
"""
import os
import signal
import threading
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, LaserScan
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import UInt16
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry

from ros1_sub import MultiSubscriber, Publisher

CFG = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ros1_relay.yaml')))
DRV = CFG['drive']
TYPES = {LaserScan: 'sensor_msgs/LaserScan', Imu: 'sensor_msgs/Imu', UInt16: 'std_msgs/UInt16'}
ROS2_TYPE = {'/scan': LaserScan, '/imu': Imu, '/ros_robot_controller/battery': UInt16}


class Relay(Node):
    def __init__(self):
        super().__init__('ros1_relay')
        self.counts = {}
        for src, outs in CFG['ros1_to_ros2'].items():
            cls = ROS2_TYPE[src]
            pubs = [self.create_publisher(cls, t, qos_profile_sensor_data if cls is not UInt16 else 1) for t in outs]
            MultiSubscriber(CFG['master'], src, TYPES[cls], lambda m, c=cls, p=pubs, s=src: self.forward(s, c, p, m))
        if CFG.get('tf', True):
            self.tf_pub = self.create_publisher(TFMessage, '/tf', 100)
            self.tf_static_pub = self.create_publisher(
                TFMessage, '/tf_static', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.static = {}
            self.odom_raw = CFG.get('odom_tf', 'ekf') == 'odom_raw'
            MultiSubscriber(CFG['master'], '/tf', 'tf2_msgs/TFMessage', self.on_tf)
            if self.odom_raw:     # odom -> base_footprint from the wheel odometry (see ros1_relay.yaml)
                # also as a plain ROS 2 topic: readers that need it fresh skip the busy /tf stream
                t2 = CFG.get('odom_ros2_topic', '')
                self.odom_pub = self.create_publisher(Odometry, t2, qos_profile_sensor_data) if t2 else None
                MultiSubscriber(CFG['master'], CFG.get('odom_raw_topic', '/odom_raw'), 'nav_msgs/Odometry', self.on_odom_raw)
            MultiSubscriber(CFG['master'], '/tf_static', 'tf2_msgs/TFMessage', self.on_tf_static)
        self.out = Publisher(CFG['master'], DRV['ros1_cmd'], 'geometry_msgs/Twist')
        self.last_cmd, self.moving = 0.0, False
        self.cmd_lock = threading.Lock()
        self.create_subscription(Twist, DRV['ros2_cmd'], self.on_cmd, 10)
        self.create_timer(0.1, self.watchdog)
        self.create_timer(10.0, self.report)
        self.get_logger().info(f'relaying {list(CFG["ros1_to_ros2"])} from ROS 1; '
                               f'{DRV["ros2_cmd"]} -> ROS 1 {DRV["ros1_cmd"]}')

    def forward(self, src, cls, pubs, m):
        msg = cls()
        if cls is LaserScan:
            msg.header.frame_id = m['frame']
            for k in ('angle_min', 'angle_max', 'angle_increment', 'time_increment', 'scan_time', 'range_min', 'range_max'):
                setattr(msg, k, float(m[k]))
            msg.ranges, msg.intensities = list(m['ranges']), list(m['intensities'])
        elif cls is Imu:
            msg.header.frame_id = m['frame']
            q, w, a = m['orientation'], m['angular_velocity'], m['linear_acceleration']
            msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = q
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = w
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = a
        else:
            msg.data = int(m['data'])
        if hasattr(msg, 'header'):
            msg.header.stamp = self.stamp(m['stamp'])   # keep the ROS 1 time so TF lookups line up
        for p in pubs:
            p.publish(msg)
        self.counts[src] = self.counts.get(src, 0) + 1

    @staticmethod
    def stamp(t):
        from builtin_interfaces.msg import Time
        sec = int(t)
        return Time(sec=sec, nanosec=int(round((t - sec) * 1e9)) % 1000000000)

    def transforms(self, items):
        out = []
        for stamp, parent, child, xyz, q in items:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = self.stamp(stamp), parent.lstrip('/'), child.lstrip('/')
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
            out.append(t)
        return out

    def on_tf(self, items):
        ts = self.transforms(items)
        if self.odom_raw:                 # drop the EKF's odom -> base_footprint, on_odom_raw sends ours
            ts = [t for t in ts if not (t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint')]
        if ts:
            self.tf_pub.publish(TFMessage(transforms=ts))
        self.counts['/tf'] = self.counts.get('/tf', 0) + 1

    def on_odom_raw(self, m):
        item = (m['stamp'], m['frame'] or 'odom', m['child'] or 'base_footprint', m['position'], m['orientation'])
        self.tf_pub.publish(TFMessage(transforms=self.transforms([item])))
        if self.odom_pub is not None:
            o = Odometry()
            o.header.stamp, o.header.frame_id, o.child_frame_id = self.stamp(m['stamp']), item[1].lstrip('/'), item[2].lstrip('/')
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = m['position']
            q = o.pose.pose.orientation
            q.x, q.y, q.z, q.w = m['orientation']
            o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = m['linear']
            o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = m['angular']
            self.odom_pub.publish(o)
        self.counts['/odom_raw'] = self.counts.get('/odom_raw', 0) + 1

    def on_tf_static(self, items):
        # each ROS 1 static publisher sends its own set; ROS 2 latches one message, so send them all
        for t in self.transforms(items):
            self.static[(t.header.frame_id, t.child_frame_id)] = t
        self.tf_static_pub.publish(TFMessage(transforms=list(self.static.values())))

    def on_cmd(self, m):
        clamp = lambda v, lim: max(-lim, min(lim, float(v)))
        vx, vy = clamp(m.linear.x, DRV['max_linear']), clamp(m.linear.y, DRV['max_linear'])
        wz = clamp(m.angular.z, DRV['max_angular'])
        with self.cmd_lock:
            self.out.publish_twist(vx, vy, wz)
            self.last_cmd = time.time()
            self.moving = bool(vx or vy or wz)

    def watchdog(self):
        with self.cmd_lock:
            if self.moving and time.time() - self.last_cmd > DRV['timeout_s']:
                self.out.publish_twist()
                self.moving = False
                self.get_logger().warn('no drive command for a while: sent stop')

    def report(self):
        self.get_logger().info(f'last 10 s: {self.counts} | ROS 1 motor node connected: {self.out.subscribers() > 0}')
        self.counts = {}

    def stop(self):
        for _ in range(5):
            self.out.publish_twist()
            time.sleep(0.02)
        self.out.close()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, signal.default_int_handler)
    node = Relay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
