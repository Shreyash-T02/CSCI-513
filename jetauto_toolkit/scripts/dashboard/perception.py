"""Depth camera view, live coloured point cloud, and RTAB-Map's 3D map for the dashboard.

Inputs (ROS 2): the Astra camera from camera/astra_bridge.py (colour + depth registered to
colour + camera_info) and RTAB-Map's cloud_map. Clouds go to the page as binary WebSocket
frames: uint8 kind (1 = live, robot frame; 2 = map, map frame), 3 pad bytes, uint32 count,
int16 xyz in mm (count*3), uint8 rgb (count*3).
"""
import struct
import threading
import time

import cv2
import numpy as np
import rclpy.time
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

LIVE, MAP = 1, 2


def pack(kind, xyz_m, rgb):
    xyz = np.clip(np.round(xyz_m * 1000), -32767, 32767).astype('<i2')
    return struct.pack('<B3xI', kind, len(xyz)) + xyz.tobytes() + rgb.astype(np.uint8).tobytes()


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], np.float32)


class Perception:
    def __init__(self, node, cfg, base_frame):
        self.node, self.P, self.base = node, cfg, base_frame
        self.lock = threading.Lock()
        self.depth = self.color = self.info = None
        self.depth_seq = 0
        self.depth_jpeg, self.depth_jpeg_seq = None, -1
        self.map_msg, self.map_sent_at = None, 0.0
        sub = node.create_subscription
        sub(Image, cfg['depth'], self.on_depth, qos_profile_sensor_data)
        sub(Image, cfg['color'], self.on_color, qos_profile_sensor_data)
        sub(CameraInfo, cfg['info'], self.on_info, qos_profile_sensor_data)
        sub(PointCloud2, cfg['map_cloud'], self.on_map_cloud,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))

    # ---- inputs
    def on_depth(self, m):
        self.node.tick(self.P['depth'])
        if m.encoding.upper() not in ('16UC1', 'MONO16'):
            return
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width]
        with self.lock:
            self.depth = (d, m.header.frame_id)
            self.depth_seq += 1

    def on_color(self, m):
        if m.encoding not in ('bgr8', 'rgb8'):
            return
        c = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // 3, 3)[:, :m.width]
        with self.lock:
            self.color = c[:, :, ::-1] if m.encoding == 'bgr8' else c    # store as RGB

    def on_info(self, m):
        with self.lock:
            self.info = (m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height)

    def on_map_cloud(self, m):
        self.node.tick(self.P['map_cloud'])
        with self.lock:
            self.map_msg = m

    # ---- outputs
    def depth_view(self):
        """Latest depth as a colour-mapped JPEG (near = red, far = blue); None if unchanged."""
        with self.lock:
            if self.depth is None or self.depth_seq == self.depth_jpeg_seq:
                return self.depth_jpeg, self.depth_jpeg_seq
            d, seq = self.depth[0], self.depth_seq
        scale = 255.0 / (self.P['depth_view_max_m'] * 1000)
        img = cv2.applyColorMap(255 - cv2.convertScaleAbs(d, alpha=scale), cv2.COLORMAP_TURBO)
        img[d == 0] = (24, 20, 16)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 75])
        with self.lock:
            self.depth_jpeg, self.depth_jpeg_seq = jpg.tobytes() if ok else None, seq
        return self.depth_jpeg, seq

    def live_cloud(self):
        """Coloured points from the latest depth frame, in the robot's base frame."""
        with self.lock:
            if self.depth is None or self.info is None:
                return None
            (d, frame), info, color = self.depth, self.info, self.color
        fx, fy, cx, cy, w, h = info
        s = self.P['cloud_stride']
        z = d[::s, ::s].astype(np.float32) / 1000.0
        v, u = np.mgrid[0:d.shape[0]:s, 0:d.shape[1]:s].astype(np.float32)
        ok = (z > self.P['cloud_min_m']) & (z < self.P['cloud_max_m'])
        if not ok.any():
            return None
        z, u, v = z[ok], u[ok], v[ok]
        pts = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1)       # optical frame
        try:
            t = self.node.tf.lookup_transform(self.base, frame, rclpy.time.Time()).transform
        except Exception:
            return None
        R = quat_matrix(t.rotation)
        pts = pts @ R.T + np.array([t.translation.x, t.translation.y, t.translation.z], np.float32)
        if color is not None and color.shape[:2] == d.shape:
            rgb = color[v.astype(int), u.astype(int)]
        else:
            rgb = np.full((len(pts), 3), 200, np.uint8)
        return pack(LIVE, pts, rgb)

    def map_cloud(self):
        """RTAB-Map's assembled 3D map (map frame) at most every map_cloud_period_s; None if nothing new."""
        with self.lock:
            m = self.map_msg
            if m is None or time.time() - self.map_sent_at < self.P['map_cloud_period_s']:
                return None
            self.map_msg, self.map_sent_at = None, time.time()
        f = {x.name: x.offset for x in m.fields}
        if not {'x', 'y', 'z'} <= f.keys() or m.width * m.height == 0:
            return None
        raw = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)
        col = lambda off, dt: raw[:, off:off + 4].copy().view(dt).ravel()
        xyz = np.stack([col(f['x'], '<f4'), col(f['y'], '<f4'), col(f['z'], '<f4')], axis=1)
        if 'rgb' in f or 'rgba' in f:
            packed = col(f.get('rgb', f.get('rgba')), '<u4')
            rgb = np.stack([(packed >> 16) & 255, (packed >> 8) & 255, packed & 255], axis=1)
        else:                                                   # no colour: shade by height
            hgt = np.clip(xyz[:, 2] / 1.5, 0, 1)
            rgb = np.stack([80 + 150 * hgt, 180 - 60 * hgt, 230 - 120 * hgt], axis=1)
        keep = np.isfinite(xyz).all(axis=1)
        xyz, rgb = xyz[keep], rgb[keep]
        cap = self.P['map_cloud_max_points']
        if len(xyz) > cap:
            idx = np.random.default_rng(0).choice(len(xyz), cap, replace=False)
            xyz, rgb = xyz[idx], rgb[idx]
        return pack(MAP, xyz, rgb)
