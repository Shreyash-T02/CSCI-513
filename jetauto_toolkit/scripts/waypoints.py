#!/usr/bin/env python3
"""Teach-and-repeat waypoints on top of Nav2 (run nav_start.sh first).

  waypoints.py teach <name>          drive with Xbox; press A (or Enter) to save the
                                     robot's current pose; press B (or type q) to finish
  waypoints.py run <name> [--loop]   visit the saved poses in order
  waypoints.py list
"""
import json, math, sys, threading
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import Joy
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

DIR = Path(__file__).resolve().parent.parent / 'waypoints'
BTN_A, BTN_B = 0, 1


class Teacher(Node):
    def __init__(self, name):
        super().__init__('waypoint_teacher')
        self.path = DIR / f'{name}.json'
        self.points = []
        self.done = threading.Event()
        self.prev = []
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(Joy, 'joy', self.on_joy, 10)

    def on_joy(self, msg):
        pressed = lambda i: msg.buttons[i] and not (len(self.prev) > i and self.prev[i])
        if pressed(BTN_A):
            self.record()
        if pressed(BTN_B):
            self.done.set()
        self.prev = list(msg.buttons)

    def record(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time(),
                                         timeout=Duration(seconds=1.0))
        except Exception as e:
            self.get_logger().error(f'No map->base_footprint pose (is nav_start.sh running?): {e}')
            return
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        p = {'x': t.transform.translation.x, 'y': t.transform.translation.y, 'yaw': yaw}
        self.points.append(p)
        self.save()
        self.get_logger().info(f"#{len(self.points)} saved: x={p['x']:.2f} y={p['y']:.2f} "
                               f"yaw={math.degrees(yaw):.0f}°")

    def save(self):
        DIR.mkdir(exist_ok=True)
        self.path.write_text(json.dumps(self.points, indent=2))


def teach(name):
    node = Teacher(name)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    print('Drive to a spot, press A on the controller (or Enter here) to save it. B or "q" to finish.')
    def stdin_loop():
        for line in sys.stdin:
            if line.strip().lower() == 'q':
                break
            node.record()
        node.done.set()
    threading.Thread(target=stdin_loop, daemon=True).start()
    node.done.wait()
    print(f'Saved {len(node.points)} waypoints to {node.path}')


def run(name, loop):
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
    points = json.loads((DIR / f'{name}.json').read_text())
    nav = BasicNavigator()
    nav.waitUntilNav2Active()
    def pose(p):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = nav.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = p['x'], p['y']
        ps.pose.orientation.z = math.sin(p['yaw'] / 2)
        ps.pose.orientation.w = math.cos(p['yaw'] / 2)
        return ps
    while True:
        nav.followWaypoints([pose(p) for p in points])
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb:
                print(f'\rheading to waypoint {fb.current_waypoint + 1}/{len(points)}', end='')
        result = nav.getResult()
        print(f'\nresult: {result.name}')
        if not loop or result != TaskResult.SUCCEEDED:
            break


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('teach', 'run', 'list'):
        sys.exit(__doc__)
    if sys.argv[1] == 'list':
        for f in sorted(DIR.glob('*.json')):
            print(f.stem, len(json.loads(f.read_text())), 'points')
        return
    rclpy.init()
    try:
        name = sys.argv[2] if len(sys.argv) > 2 else 'bedroom'
        teach(name) if sys.argv[1] == 'teach' else run(name, '--loop' in sys.argv)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
