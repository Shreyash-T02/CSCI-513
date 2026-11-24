#!/usr/bin/env python3
"""Robot Shazam dashboard served from the Jetson: every sensor, the 3D robot model from the
URDF, the SLAM map, the depth camera with a live coloured point cloud, RTAB-Map's 3D map,
the CSCI-513 project topics, and drive controls with an e-stop.

    ./dashboard.sh        then open http://<robot ip>:8090 on a laptop or phone

One process: a ROS 2 node (spun in its own thread) keeps the latest value of each topic;
a tornado web server pushes them to every open page over a WebSocket and takes drive
commands back. Settings: dashboard.yaml.

Safety: the motor node keeps the last command it gets, so driving from the page only
continues while the page keeps sending (it does at 10 Hz while a control is held).
After drive.timeout_s of silence (tab closed, Wi-Fi drop) this sends one zero command.
"""
import base64
import collections
import json
import math
import os
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import rclpy
import tornado.gen
import tornado.ioloop
import tornado.iostream
import tornado.web
import tornado.websocket
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from ros_robot_controller_msgs.msg import BuzzerState, MotorsState
from sensor_msgs.msg import CompressedImage, Image, Imu, Joy, LaserScan
from std_msgs.msg import Bool, UInt16
from tf2_ros import Buffer, TransformListener

from perception import Perception
from project_topics import ProjectTopics

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = yaml.safe_load(open(os.environ.get('DASHBOARD_CONFIG', os.path.join(HERE, 'dashboard.yaml'))))
T, DRV, FR = CFG['topics'], CFG['drive'], CFG['frames']


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rpy_of(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return roll, pitch, yaw_of(q)


def r(v, n=3):
    return round(float(v), n)


class Robot(Node):
    def __init__(self):
        super().__init__('dashboard')
        self.lock = threading.Lock()
        self.s = dict(battery_v=None, imu=None, odom=None, cmd=None, wheels={}, estop=False, joy=None)
        self.stamps = collections.defaultdict(lambda: collections.deque(maxlen=200))
        self.stamp_lock = threading.Lock()   # callbacks run on the ROS and web threads
        self.scan = None
        self.map_msg = None
        self.map_payload = None
        self.map_encoded_at = 0.0
        self.jpeg, self.jpeg_seq, self.jpeg_at = None, 0, 0.0
        self.camera_topic, self.camera_sub = None, None
        self.camera_clients = 0
        self.drive = (0.0, 0.0, 0.0)
        self.drive_at = 0.0
        self.driving = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        sub = self.create_subscription
        sub(UInt16, T['battery'], self.on_battery, 1)
        sub(Imu, T['imu'], self.on_imu, qos_profile_sensor_data)
        sub(Odometry, T['odom'], self.on_odom, 10)
        sub(LaserScan, T['scan'], self.on_scan, qos_profile_sensor_data)
        sub(OccupancyGrid, T['map'], self.on_map, map_qos)
        sub(MotorsState, T['wheels'], self.on_wheels, 10)
        sub(Twist, DRV['cmd_topic'], self.on_cmd, 10)
        sub(Bool, DRV['estop_topic'], self.on_estop, latched)
        sub(Joy, T['joy'], self.on_joy, 10)
        self.cmd_pub = self.create_publisher(Twist, DRV['cmd_topic'], 1)
        self.estop_pub = self.create_publisher(Bool, DRV['estop_topic'], latched)
        self.buzzer_pub = self.create_publisher(BuzzerState, '/ros_robot_controller/set_buzzer', 1)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.estop_also = [self.create_publisher(Bool, t, latched) for t in DRV.get('estop_also', [])]
        self.perc = Perception(self, CFG['perception'], FR['base'])
        self.project = ProjectTopics(self, CFG['project'])
        self.create_timer(0.05, self.drive_tick)
        self.create_timer(2.0, self.find_camera)

    def tick(self, name):
        with self.stamp_lock:
            self.stamps[name].append(time.time())

    def rates(self):
        now = time.time()
        out = {}
        with self.stamp_lock:
            stamps = {n: list(q) for n, q in self.stamps.items()}
        for name, q in stamps.items():
            recent = [t for t in q if now - t < 3.0]
            out[name] = dict(hz=r(len(recent) / 3.0, 1) if len(recent) > 1 else 0.0,
                             age=r(now - q[-1], 1) if q else None)
        return out

    # ---- sensors
    def on_battery(self, m):
        self.tick(T['battery'])
        with self.lock:
            self.s['battery_v'] = m.data / 1000.0

    def on_imu(self, m):
        self.tick(T['imu'])
        roll, pitch, yaw = rpy_of(m.orientation)
        g, a = m.angular_velocity, m.linear_acceleration
        with self.lock:
            self.s['imu'] = dict(roll=r(math.degrees(roll), 1), pitch=r(math.degrees(pitch), 1),
                                 yaw=r(math.degrees(yaw), 1), gx=r(g.x), gy=r(g.y), gz=r(g.z),
                                 ax=r(a.x, 2), ay=r(a.y, 2), az=r(a.z, 2))

    def on_odom(self, m):
        self.tick(T['odom'])
        p, tw = m.pose.pose, m.twist.twist
        with self.lock:
            self.s['odom'] = dict(x=r(p.position.x), y=r(p.position.y), yaw=r(yaw_of(p.orientation)),
                                  vx=r(tw.linear.x), vy=r(tw.linear.y), wz=r(tw.angular.z))

    def on_scan(self, m):
        self.tick(T['scan'])
        n = len(m.ranges)
        step = max(1, n // 360)
        ranges = [int(x * 100) if math.isfinite(x) and m.range_min < x < m.range_max else 0
                  for x in m.ranges[::step]]
        with self.lock:
            self.scan = dict(type='scan', amin=r(m.angle_min, 4), inc=r(m.angle_increment * step, 5),
                             ranges_cm=ranges, yaw=math.radians(FR['lidar_yaw_deg']))

    def on_map(self, m):
        self.tick(T['map'])
        with self.lock:
            self.map_msg = m

    def on_wheels(self, m):
        self.tick(T['wheels'])
        with self.lock:
            for w in m.data:
                self.s['wheels'][int(w.id)] = r(w.rps, 2)

    def on_cmd(self, m):
        self.tick(DRV['cmd_topic'])
        with self.lock:
            self.s['cmd'] = dict(vx=r(m.linear.x), vy=r(m.linear.y), wz=r(m.angular.z))

    def on_estop(self, m):
        self.tick(DRV['estop_topic'])
        with self.lock:
            self.s['estop'] = bool(m.data)

    def on_joy(self, m):
        self.tick(T['joy'])
        with self.lock:
            self.s['joy'] = dict(axes=[r(a, 2) for a in m.axes], buttons=list(m.buttons))

    # ---- camera: subscribe to the first camera topic that exists
    def find_camera(self):
        if self.camera_sub is not None:
            return
        types = dict(self.get_topic_names_and_types())
        for name in T['camera']:
            for typ in types.get(name, []):
                if typ in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage'):
                    cls, cb = (Image, self.on_image) if typ.endswith('/Image') else (CompressedImage, self.on_compressed)
                    self.camera_sub = self.create_subscription(cls, name, cb, qos_profile_sensor_data)
                    self.camera_topic = name
                    self.get_logger().info(f'camera: {name}')
                    return

    def want_frame(self):
        self.tick(self.camera_topic)
        return self.camera_clients > 0 and time.time() - self.jpeg_at >= 1.0 / T['camera_fps']

    def on_image(self, m):
        if not self.want_frame():
            return
        buf = np.frombuffer(m.data, np.uint8)
        enc = m.encoding.lower()
        try:
            if enc in ('rgb8', 'bgr8'):
                img = buf.reshape(m.height, m.step // 3, 3)[:, :m.width]
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else img
            elif enc == 'mono8':
                img = buf.reshape(m.height, m.step)[:, :m.width]
            elif enc in ('16uc1', 'mono16'):                       # depth image -> colour map
                d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width]
                img = cv2.applyColorMap(cv2.convertScaleAbs(d, alpha=255.0 / 4000), cv2.COLORMAP_TURBO)
            elif enc in ('yuv422', 'yuv422_yuy2', 'yuyv'):
                img = cv2.cvtColor(buf.reshape(m.height, m.step // 2, 2)[:, :m.width], cv2.COLOR_YUV2BGR_YUYV)
            else:
                return
        except ValueError:
            return
        self.store_jpeg(img)

    def on_compressed(self, m):
        if not self.want_frame():
            return
        if 'jpeg' in m.format or 'jpg' in m.format:
            self.set_jpeg(bytes(m.data))
        else:
            img = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                self.store_jpeg(img)

    def store_jpeg(self, img):
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, T['camera_jpeg_quality']])
        if ok:
            self.set_jpeg(jpg.tobytes())

    def set_jpeg(self, data):
        with self.lock:
            self.jpeg, self.jpeg_seq, self.jpeg_at = data, self.jpeg_seq + 1, time.time()

    # ---- pose, map
    def pose(self):
        for parent in (FR['map'], FR['odom']):
            try:
                t = self.tf.lookup_transform(parent, FR['base'], rclpy.time.Time())
            except Exception:
                continue
            tr = t.transform
            return dict(frame=parent, x=r(tr.translation.x), y=r(tr.translation.y), yaw=r(yaw_of(tr.rotation)))
        return None

    def map_update(self):
        """Encode the latest map as a PNG at most every map_period_s; None if nothing new."""
        with self.lock:
            m = self.map_msg
        if m is None or time.time() - self.map_encoded_at < CFG['server']['map_period_s']:
            return None
        with self.lock:
            if self.map_msg is m:
                self.map_msg = None
        w, h = m.info.width, m.info.height
        g = np.array(m.data, np.int8).reshape(h, w)[::-1]          # row 0 = top of the image
        rgba = np.zeros((h, w, 4), np.uint8)
        rgba[g == 0] = (38, 47, 61, 255)                           # free floor
        rgba[g > 50] = (226, 232, 240, 255)                        # walls
        rgba[(g > 0) & (g <= 50)] = (82, 94, 112, 255)             # uncertain
        ok, png = cv2.imencode('.png', cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGRA))
        o = m.info.origin.position
        self.map_encoded_at = time.time()
        self.map_payload = dict(type='map', png=base64.b64encode(png.tobytes()).decode(),
                                res=m.info.resolution, ox=o.x, oy=o.y, w=w, h=h)
        return self.map_payload

    def snapshot(self):
        with self.lock:
            s = json.loads(json.dumps(self.s))
            jpeg_seq = self.jpeg_seq
        s.update(type='state', t=time.time(), pose=self.pose(), rates=self.rates(),
                 camera=self.camera_topic, camera_seq=jpeg_seq, driving=self.driving,
                 depth=self.perc.depth is not None, project=self.project.state)
        return s

    # ---- control
    def set_drive(self, vx, vy, wz):
        clamp = lambda v, m: max(-m, min(m, float(v)))
        with self.lock:
            self.drive = (clamp(vx, DRV['max_linear']), clamp(vy, DRV['max_linear']), clamp(wz, DRV['max_angular']))
            self.drive_at = time.time()

    def drive_tick(self):
        with self.lock:
            vx, vy, wz = self.drive
            fresh = time.time() - self.drive_at < DRV['timeout_s']
            estop = self.s['estop']
        if fresh and not estop and DRV['enabled']:
            self.send(vx, vy, wz)
            self.driving = True
        elif self.driving:
            self.send()
            self.driving = False

    def send(self, vx=0.0, vy=0.0, wz=0.0):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = vx, vy, wz
        self.cmd_pub.publish(t)

    def set_estop(self, on):
        if on:
            with self.lock:
                self.drive_at = 0.0
            self.send()
        self.estop_pub.publish(Bool(data=bool(on)))
        for p in self.estop_also:   # project hw_adapter e-stop latches; it ignores false
            p.publish(Bool(data=bool(on)))

    def beep(self):
        self.buzzer_pub.publish(BuzzerState(freq=1900, on_time=0.1, off_time=0.05, repeat=2))


# ---- robot model (URDF from xacro) for the 3D view
def floats(s, n=3):
    return [float(x) for x in (s or ' '.join(['0'] * n)).split()]


def load_robot():
    share = get_package_share_directory(CFG['robot']['description_pkg'])
    src = os.path.join(share, CFG['robot']['xacro'])
    urdf = subprocess.run(['xacro', src], capture_output=True, text=True, check=True).stdout
    root = ET.fromstring(urdf)
    colors = {m.get('name'): floats(m.find('color').get('rgba'), 4)
              for m in root.findall('material') if m.find('color') is not None}
    links = {}
    for link in root.findall('link'):
        vis = []
        for v in link.findall('visual'):
            o, g = v.find('origin'), v.find('geometry')
            mat = v.find('material')
            rgba = None
            if mat is not None:
                c = mat.find('color')
                rgba = floats(c.get('rgba'), 4) if c is not None else colors.get(mat.get('name'))
            item = dict(xyz=floats(o.get('xyz') if o is not None else None),
                        rpy=floats(o.get('rpy') if o is not None else None), rgba=rgba)
            mesh = g.find('mesh')
            if mesh is not None:
                item.update(mesh=os.path.basename(mesh.get('filename')), scale=floats(mesh.get('scale') or '1 1 1'))
            elif g.find('box') is not None:
                item.update(box=floats(g.find('box').get('size')))
            elif g.find('cylinder') is not None:
                c = g.find('cylinder')
                item.update(cylinder=[float(c.get('radius')), float(c.get('length'))])
            else:
                continue
            vis.append(item)
        links[link.get('name')] = vis
    joints = []
    for j in root.findall('joint'):
        o, ax = j.find('origin'), j.find('axis')
        joints.append(dict(name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'),
                           child=j.find('child').get('link'),
                           xyz=floats(o.get('xyz') if o is not None else None),
                           rpy=floats(o.get('rpy') if o is not None else None),
                           axis=floats(ax.get('xyz') if ax is not None else '1 0 0')))
    return dict(name=root.get('name'), links=links, joints=joints), os.path.join(share, 'meshes')


# ---- web
class Hub:
    clients = set()
    map_cloud = None      # last 3D map frame, for pages that connect later


class WS(tornado.websocket.WebSocketHandler):
    def open(self):
        Hub.clients.add(self)
        node = self.application.settings['node']
        self.write_message(json.dumps(dict(type='hello', name=CFG['name'], drive=DRV, battery=CFG['robot'],
                                           topics=T, frames=FR, perception=CFG['perception'])))
        if node.map_payload:
            self.write_message(json.dumps(node.map_payload))
        if Hub.map_cloud:
            self.write_message(Hub.map_cloud, binary=True)

    def on_message(self, raw):
        node = self.application.settings['node']
        try:
            m = json.loads(raw)
        except ValueError:
            return
        op = m.get('op')
        if op == 'drive':
            node.set_drive(m.get('vx', 0), m.get('vy', 0), m.get('wz', 0))
        elif op == 'stop':
            node.set_drive(0, 0, 0)
        elif op == 'estop':
            node.set_estop(bool(m.get('on')))
        elif op == 'beep':
            node.beep()

    def on_close(self):
        Hub.clients.discard(self)


def broadcast(msg):
    binary = isinstance(msg, bytes)
    data = msg if binary else json.dumps(msg)
    for c in list(Hub.clients):
        try:
            c.write_message(data, binary=binary)
        except tornado.websocket.WebSocketClosedError:
            Hub.clients.discard(c)


class Camera(tornado.web.RequestHandler):
    """MJPEG stream of the camera topic (only encoded while someone is watching)."""
    async def get(self):
        node = self.settings['node']
        self.set_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.set_header('Cache-Control', 'no-store')
        node.camera_clients += 1
        seq = -1
        try:
            while True:
                with node.lock:
                    jpg, s = node.jpeg, node.jpeg_seq
                if jpg is not None and s != seq:
                    seq = s
                    self.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n')
                    await self.flush()
                await tornado.gen.sleep(0.03)
        except tornado.iostream.StreamClosedError:
            pass
        finally:
            node.camera_clients -= 1


class DepthCamera(tornado.web.RequestHandler):
    """MJPEG stream of the depth image, colour-mapped (near = red, far = blue)."""
    async def get(self):
        perc = self.settings['node'].perc
        self.set_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.set_header('Cache-Control', 'no-store')
        seq = -1
        try:
            while True:
                jpg, s = perc.depth_view()
                if jpg is not None and s != seq:
                    seq = s
                    self.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n')
                    await self.flush()
                await tornado.gen.sleep(0.1)
        except tornado.iostream.StreamClosedError:
            pass


class RobotModel(tornado.web.RequestHandler):
    def get(self):
        self.set_header('Content-Type', 'application/json')
        self.write(json.dumps(self.settings['model']))


class Index(tornado.web.RequestHandler):
    def get(self):
        self.set_header('Cache-Control', 'no-store')
        with open(os.path.join(HERE, 'index.html'), 'rb') as f:
            self.set_header('Content-Type', 'text/html; charset=utf-8')
            self.write(f.read())


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Robot()
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    try:
        model, mesh_dir = load_robot()
    except Exception as e:  # dashboard still works without the 3D model
        node.get_logger().warn(f'robot model unavailable: {e}')
        model, mesh_dir = dict(name='robot', links={}, joints=[]), HERE
    app = tornado.web.Application([
        (r'/', Index), (r'/ws', WS), (r'/camera.mjpg', Camera), (r'/depth.mjpg', DepthCamera), (r'/api/robot', RobotModel),
        (r'/mesh/(.*)', tornado.web.StaticFileHandler, dict(path=mesh_dir)),
        (r'/static/(.*)', tornado.web.StaticFileHandler, dict(path=os.path.join(HERE, 'static'))),
    ], node=node, model=model, compress_response=True)
    port = CFG['server']['port']
    try:
        app.listen(port)
    except OSError as e:
        node.get_logger().error(f'port {port}: {e.strerror}. Change server.port in dashboard.yaml.')
        node.destroy_node()
        rclpy.try_shutdown()
        os._exit(1)  # the spin thread may still hold the context; exit without a C++ abort
    loop = tornado.ioloop.IOLoop.current()
    tornado.ioloop.PeriodicCallback(lambda: broadcast(node.snapshot()), 1000 / CFG['server']['push_hz']).start()

    def push_scan():
        with node.lock:
            s = node.scan
        if s:
            broadcast(s)
        mp = node.map_update()
        if mp:
            broadcast(mp)
    tornado.ioloop.PeriodicCallback(push_scan, 1000 / CFG['server']['scan_hz']).start()

    def push_clouds():
        if not Hub.clients:
            return
        live = node.perc.live_cloud()
        if live:
            broadcast(live)
        mc = node.perc.map_cloud()
        if mc:
            Hub.map_cloud = mc
            broadcast(mc)
    tornado.ioloop.PeriodicCallback(push_clouds, 1000 / CFG['perception']['cloud_hz']).start()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: loop.add_callback_from_signal(loop.stop))
    node.get_logger().info(f'dashboard on http://0.0.0.0:{port}  (Ctrl+C to stop)')
    try:
        loop.start()
    finally:
        node.send()  # never leave the motors on a non-zero command
        time.sleep(0.1)
        rclpy.try_shutdown()  # stop the spin thread before destroying the node
        spinner.join(timeout=2)
        node.destroy_node()


if __name__ == '__main__':
    main()
