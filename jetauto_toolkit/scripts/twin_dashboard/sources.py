"""Where the robot data comes from: the real robot over ROS 2 (RosSource) or a simulated one
(FakeSource, no ROS needed, for a laptop). Both offer the same small interface:

    start(), close()
    snapshot()            -> dict: battery_v, imu, pose (SLAM map), odom_pose, cmd_seen, estop
    scan_xy()             -> lidar points in the robot frame (x ahead, y left), thinned
    rate(name)            -> {"hz", "age"} for a sensor dot (names from the yaml sensors list + "pose")
    cmd_publishers()      -> nodes publishing /controller/cmd_vel (who drives the motors)
    node_names()          -> ROS node names (service "already running" check)
    send_twist(vx, vy, wz), send_estop(on)
"""
from __future__ import annotations

import math
import random
import threading
import time

import numpy as np

from geometry import body_to_world, wrap
from status import Rates


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


class RosSource:
    name = "ros"

    def __init__(self, cfg):
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message
        from sensor_msgs.msg import Imu, LaserScan
        from std_msgs.msg import Bool, UInt16
        from tf2_ros import Buffer, TransformListener

        self.c = cfg
        self.rclpy = rclpy
        # deeper queue than the default 5: a busy process catches up instead of dropping (sensors.qos_depth)
        sensor_qos = QoSProfile(depth=int(cfg["sensors"].get("qos_depth", 5)),
                                reliability=qos_profile_sensor_data.reliability,
                                durability=qos_profile_sensor_data.durability,
                                history=qos_profile_sensor_data.history)
        self.rates = Rates(float(cfg["sensors"].get("rate_window_s", 2.0)))
        self.lock = threading.Lock()
        self.s = {"battery_v": None, "imu": None, "cmd_seen": None, "estop": False}
        self._scan = []
        rclpy.init()
        self.node = n = Node("twin_dashboard")
        self.Twist, self.Bool = Twist, Bool
        T = cfg["topics"]
        # The robot pose comes from TF. TF gets its own node and its own executor thread, so it is
        # never queued behind the IMU / lidar callbacks when the Jetson is busy (Nov 25: the pose
        # reached the page at ~6 Hz and 0.5-0.75 s old under load 17, the tests kept stopping).
        self.tf = Buffer()
        self.tf_node = Node("twin_dashboard_tf")
        self.tf_listener = TransformListener(self.tf, self.tf_node)
        # odom -> base straight from the relay's Odometry topic, newest message only, own thread: the
        # TF thread fell 0.4-0.8 s behind the /tf stream at load 10 (Nov 28) and every test was held
        self._odom = None
        self.odom_node = None
        if cfg["frames"].get("odom_topic"):
            from nav_msgs.msg import Odometry
            from rclpy.qos import HistoryPolicy, ReliabilityPolicy
            self.odom_node = Node("twin_dashboard_odom")
            self.odom_node.create_subscription(
                Odometry, cfg["frames"]["odom_topic"], self._on_odom,
                QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT))
        # one counting subscription per status dot (special handlers for the ones we read)
        special = {T["battery"]: (UInt16, self._on_battery), T["imu"]: (Imu, self._on_imu),
                   T["scan"]: (LaserScan, self._on_scan)}
        self.sensor_names = {}
        for sdef in cfg["sensors"]["list"]:
            self.sensor_names[sdef["topic"]] = sdef["name"]
            if sdef["topic"] in special:
                continue
            try:
                n.create_subscription(get_message(sdef["type"]), sdef["topic"],
                                      lambda _m, k=sdef["name"]: self.rates.tick(k), sensor_qos)
            except (AttributeError, ModuleNotFoundError, ValueError) as e:
                print(f"sensor {sdef['name']}: cannot subscribe ({e})")
        for topic, (typ, cb) in special.items():
            n.create_subscription(typ, topic, cb, sensor_qos if typ is not UInt16 else 10)
        n.create_subscription(Twist, T["cmd"], self._on_cmd, 10)
        n.create_subscription(Bool, T["estop"], self._on_estop, 10)
        self.pub_cmd = n.create_publisher(Twist, T["cmd"], 1)
        self.pub_estop = [n.create_publisher(Bool, t, 1) for t in [T["estop"]] + list(T["estop_also"])]
        self.lidar_yaw = math.radians(cfg["frames"]["lidar_yaw_deg"])
        self._last_pose_stamp = None

    def _tick(self, topic):
        name = self.sensor_names.get(topic)
        if name:
            self.rates.tick(name)

    def _on_battery(self, m):
        self._tick(self.c["topics"]["battery"])
        with self.lock:
            self.s["battery_v"] = m.data / 1000.0

    def _on_imu(self, m):
        self._tick(self.c["topics"]["imu"])
        roll, pitch = _rpy(m.orientation)
        a, w = m.linear_acceleration, m.angular_velocity
        with self.lock:
            self.s["imu"] = {"ax": a.x, "ay": a.y, "az": a.z, "gx": w.x, "gy": w.y, "gz": w.z,
                             "roll": roll, "pitch": pitch}

    def _on_scan(self, m):
        self._tick(self.c["topics"]["scan"])
        r = np.asarray(m.ranges, dtype=np.float32)          # numpy: no per-point Python loop
        a = m.angle_min + self.lidar_yaw + m.angle_increment * np.arange(len(r), dtype=np.float32)
        ok = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
        pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
        with self.lock:
            self._scan = pts.tolist()

    def _on_cmd(self, m):
        with self.lock:
            self.s["cmd_seen"] = {"vx": m.linear.x, "vy": m.linear.y, "wz": m.angular.z, "t": time.monotonic()}

    def _on_estop(self, m):
        with self.lock:
            self.s["estop"] = bool(m.data)

    def _tf(self, parent, child):
        from rclpy.time import Time
        try:
            tr = self.tf.lookup_transform(parent, child, Time())
        except Exception:
            return None
        t = tr.transform
        st = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        now = self.node.get_clock().now().nanoseconds * 1e-9
        return {"x": t.translation.x, "y": t.translation.y, "yaw": _yaw(t.rotation), "age": now - st, "stamp": st}

    def start(self):
        from rclpy.executors import SingleThreadedExecutor
        threading.Thread(target=self.rclpy.spin, args=(self.node,), daemon=True).start()
        self.tf_exec = SingleThreadedExecutor()
        self.tf_exec.add_node(self.tf_node)
        threading.Thread(target=self.tf_exec.spin, daemon=True, name="tf").start()
        if self.odom_node is not None:
            self.odom_exec = SingleThreadedExecutor()
            self.odom_exec.add_node(self.odom_node)
            threading.Thread(target=self.odom_exec.spin, daemon=True, name="odom").start()

    def _on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self._odom = (p.x, p.y, _yaw(q), st)

    def _odom_pose(self, F):
        """odom -> base from the Odometry topic when it is fresh, else from TF."""
        o = self._odom
        if o is not None:
            age = self.node.get_clock().now().nanoseconds * 1e-9 - o[3]
            if age < float(F.get("odom_topic_max_age_s", 1.0)):
                return {"x": o[0], "y": o[1], "yaw": o[2], "age": age, "stamp": o[3]}
        return self._tf(F["odom"], F["base"])

    def _pose(self, F):
        """map -> base as latest map->odom x latest odom->base (see frames.slam_max_age_s)."""
        max_slam = float(F.get("slam_max_age_s", 0))
        if max_slam <= 0:
            return self._tf(F["map"], F["base"])
        mo, ob = self._tf(F["map"], F["odom"]), self._odom_pose(F)
        if mo is None or ob is None or mo["age"] > max_slam:
            return None
        c, s_ = math.cos(mo["yaw"]), math.sin(mo["yaw"])
        return {"x": mo["x"] + c * ob["x"] - s_ * ob["y"], "y": mo["y"] + s_ * ob["x"] + c * ob["y"],
                "yaw": math.atan2(math.sin(mo["yaw"] + ob["yaw"]), math.cos(mo["yaw"] + ob["yaw"])),
                "age": ob["age"], "stamp": ob["stamp"], "slam_age": mo["age"]}

    def snapshot(self):
        F = self.c["frames"]
        pose = self._pose(F)
        if pose and pose["stamp"] != self._last_pose_stamp:
            self._last_pose_stamp = pose["stamp"]
            self.rates.tick("pose")
        with self.lock:
            s = dict(self.s)
        s["pose"], s["odom_pose"] = pose, self._tf(F["odom"], F["base"])
        return s

    def scan_xy(self):
        with self.lock:
            return list(self._scan)

    def rate(self, name):
        return self.rates.get(name)

    def cmd_publishers(self):
        return [f"{i.node_namespace.rstrip('/')}/{i.node_name}"
                for i in self.node.get_publishers_info_by_topic(self.c["topics"]["cmd"])]

    def node_names(self):
        return [n for n, _ in self.node.get_node_names_and_namespaces()]

    def send_twist(self, vx, vy, wz):
        m = self.Twist()
        m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.pub_cmd.publish(m)

    def send_estop(self, on):
        for p in self.pub_estop:
            p.publish(self.Bool(data=bool(on)))

    def close(self):
        try:
            self.send_twist(0, 0, 0)
            self.tf_exec.shutdown()
            if self.odom_node is not None:
                self.odom_exec.shutdown()
                self.odom_node.destroy_node()
            self.tf_node.destroy_node()
            self.node.destroy_node()
            self.rclpy.try_shutdown()
        except Exception:
            pass


class FakeSource:
    """A simulated robot in a walled room: answers /controller/cmd_vel with the real robot's delay,
    publishes a lidar scan, IMU, battery and a SLAM-like pose. Needs no ROS."""
    name = "fake"

    def __init__(self, cfg):
        self.c = cfg
        self.f = cfg["fake"]
        self.rates = Rates()
        self.lock = threading.Lock()
        self.pose = [0.0, 0.0, 0.0]
        self.pose_t = time.monotonic()
        self.pose_rep = [0.0, 0.0, 0.0]               # what the "SLAM" reports
        self.v = [0.0, 0.0, 0.0]
        self._act = (0.0, 0.0, 0.0)
        self.cmd = (0.0, 0.0, 0.0)
        self.t_cmd = -1e9
        self.pending = []
        self.estop = False
        self.battery_v = self.f["battery_start_v"]
        self.gz = 0.0
        self.publishers = set()
        self._scan = []
        self.stop = False
        self.t0 = time.monotonic()

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        dt, t0, k = 0.02, time.monotonic(), 0
        delay, acc = self.c["twin"]["dead_time_s"], self.c["twin"]["accel"]
        while not self.stop:
            time.sleep(dt)
            now = time.monotonic()
            k += 1
            with self.lock:
                # relay timeout (0.5 s) like ros1_relay: no command -> stop
                cmd = self.cmd if now - self.t_cmd < 0.5 and not self.estop else (0.0, 0.0, 0.0)
                self.pending.append((now, cmd))
                while self.pending and now - self.pending[0][0] >= delay:
                    self._act = self.pending.pop(0)[1]     # the command that acts now
                act = self._act
                for i in range(3):
                    lim = acc * dt if i < 2 else 3.0 * dt
                    self.v[i] += max(-lim, min(lim, act[i] - self.v[i]))
                wx, wy = body_to_world(self.pose[2], self.v[0], self.v[1])
                nx, ny = self.pose[0] + wx * dt, self.pose[1] + wy * dt
                if not self._hits(nx, ny):
                    self.pose[0], self.pose[1] = nx, ny
                self.pose[2] = wrap(self.pose[2] + self.v[2] * dt)
                stall = self.f.get("pose_stall_every_s", 0)
                if not (stall and (now - self.t0) % stall < self.f["pose_stall_s"]):
                    self.pose_t = now                     # the reported pose freezes during a stall
                    self.pose_rep = list(self.pose)
                self.gz = self.v[2]
                moving = any(abs(x) > 1e-3 for x in self.v)
                drain = self.f["battery_drain_v_per_min"] / 60 * dt * (3 if moving else 1)
                self.battery_v -= drain
            self.rates.tick("imu", now)
            self.rates.tick("pose", now) if k % 5 == 0 else None
            if k % 4 == 0:
                self._scan_now()
                self.rates.tick("lidar", now)
            if k % 5 == 0:
                self.rates.tick("camera", now)
                self.rates.tick("depth", now)
            if k % 50 == 0:
                self.rates.tick("battery", now)
            if k % 250 == 0:
                self.rates.tick("map", now)

    def _hits(self, x, y):
        xmin, ymin, xmax, ymax = self.f["room"]
        r = 0.18
        if not (xmin + r < x < xmax - r and ymin + r < y < ymax - r):
            return True
        return any(abs(x - bx) < h + r and abs(y - by) < h + r for bx, by, h in self._boxes())

    def _boxes(self):
        """Static boxes plus the optional walker: a box going back and forth across the room."""
        boxes = list(self.f["boxes"])
        w = self.f.get("walker")
        if w:
            x, amp, period, h = w
            boxes.append((x, amp * math.sin(2 * math.pi * (time.monotonic() - self.t0) / period), h))
        return boxes

    def _scan_now(self):
        x0, y0, th = self.pose
        xmin, ymin, xmax, ymax = self.f["room"]
        boxes = self._boxes()
        pts = []
        for i in range(360):
            a = math.radians(i)
            dx, dy = math.cos(th + a), math.sin(th + a)
            best = 12.0
            for t in ((xmin - x0) / dx if dx < 0 else (xmax - x0) / dx if dx > 0 else 1e9,
                      (ymin - y0) / dy if dy < 0 else (ymax - y0) / dy if dy > 0 else 1e9):
                best = min(best, t)
            for bx, by, h in boxes:
                for t in self._ray_box(x0, y0, dx, dy, bx - h, by - h, bx + h, by + h):
                    best = min(best, t)
            if best < 12.0:
                r = best + random.gauss(0, self.f["lidar_noise_m"])
                pts.append((r * math.cos(a), r * math.sin(a)))
        with self.lock:
            self._scan = pts

    @staticmethod
    def _ray_box(x, y, dx, dy, x1, y1, x2, y2):
        tmin, tmax = -1e9, 1e9
        for o, d, lo, hi in ((x, dx, x1, x2), (y, dy, y1, y2)):
            if abs(d) < 1e-9:
                if not lo <= o <= hi:
                    return []
                continue
            a, b = (lo - o) / d, (hi - o) / d
            tmin, tmax = max(tmin, min(a, b)), min(tmax, max(a, b))
        return [tmin] if tmax >= tmin > 0 else []

    def snapshot(self):
        with self.lock:
            pose = {"x": self.pose_rep[0], "y": self.pose_rep[1], "yaw": self.pose_rep[2],
                    "age": time.monotonic() - self.pose_t, "stamp": self.pose_t}
            seen = None if time.monotonic() - self.t_cmd > 1.0 else {
                "vx": self.cmd[0], "vy": self.cmd[1], "wz": self.cmd[2], "t": self.t_cmd}
            return {"battery_v": self.battery_v + random.gauss(0, 0.01),
                    "imu": {"ax": random.gauss(0, 0.05), "ay": random.gauss(0, 0.05), "az": 9.81,
                            "gx": 0.0, "gy": 0.0, "gz": self.gz, "roll": 0.0, "pitch": 0.0},
                    "pose": pose, "odom_pose": dict(pose), "cmd_seen": seen, "estop": self.estop}

    def scan_xy(self):
        with self.lock:
            return list(self._scan)

    def rate(self, name):
        return self.rates.get(name)

    def cmd_publishers(self):
        return sorted(self.publishers) if time.monotonic() - self.t_cmd < 2.0 else []

    def node_names(self):
        return ["twin_dashboard"]

    def send_twist(self, vx, vy, wz):
        with self.lock:
            self.cmd, self.t_cmd = (float(vx), float(vy), float(wz)), time.monotonic()
            self.publishers.add("/twin_dashboard")

    def send_estop(self, on):
        with self.lock:
            self.estop = bool(on)

    def close(self):
        self.stop = True
