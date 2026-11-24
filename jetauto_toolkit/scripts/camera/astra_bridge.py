#!/usr/bin/env python3
"""Astra depth camera (ROS 1, Hiwonder's other container) -> ROS 2, depth aligned to colour.

Publishes the topics Hiwonder's RTAB-Map launch and the dashboard expect:
  /depth_cam/rgb/image_raw + camera_info      colour, bgr8
  /depth_cam/depth/image_raw + camera_info    depth in mm (16UC1), registered to the colour image
Registration uses the camera's factory calibration (get_camera_params): each depth pixel
becomes a 3D point, moves by the depth-to-colour offset, and is projected into the colour
camera; where two points land on one pixel the nearer one wins.
Settings: astra_bridge.yaml.
"""
import os
import signal
import struct
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image

from ros1_sub import Subscriber, call_service

CFG = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'astra_bridge.yaml')))
R1, R2, OUT = CFG['ros1'], CFG['ros2'], CFG['output']
SRC_W, SRC_H = 640, 480


def camera_params(master):
    """Factory calibration: depth (left) and colour (right) intrinsics, colour->depth R, t (mm)."""
    ok, p = call_service(master, R1['params_service'])
    if not ok:
        raise RuntimeError('get_camera_params failed')
    v = struct.unpack_from('<20f', p, 0)
    return dict(depth=v[0:4], color=v[4:8], R=np.array(v[8:17], np.float32).reshape(3, 3),
                t=np.array(v[17:20], np.float32))


class Bridge(Node):
    def __init__(self):
        super().__init__('astra_bridge')
        m = R1['master']
        if R1['ir_off_for_depth']:
            ok, _ = call_service(m, '/astra_cam/toggle_ir', b'\x00')
            self.get_logger().info('infrared stream switched off for depth' if ok else 'infrared stream was already off')
        cal = camera_params(m)
        self.sx, self.sy = OUT['width'] / SRC_W, OUT['height'] / SRC_H
        fx, fy, cx, cy = cal['color']
        self.K = [fx * self.sx, 0.0, cx * self.sx, 0.0, fy * self.sy, cy * self.sy, 0.0, 0.0, 1.0]
        # Depth pixel grid (every 2nd pixel: enough for a 320x240 output) as rays in the depth camera
        dfx, dfy, dcx, dcy = cal['depth']
        u, v = np.meshgrid(np.arange(0, SRC_W, 2, dtype=np.float32), np.arange(0, SRC_H, 2, dtype=np.float32))
        self.rx, self.ry = (u - dcx) / dfx, (v - dcy) / dfy
        # p_depth = R p_color + t  ->  p_color = R^T (p_depth - t)
        self.Rt, self.t = cal['R'].T, cal['t']
        self.depth_png = R1['depth'].endswith('compressedDepth')
        self.depth = Subscriber(m, R1['depth'], 'sensor_msgs/CompressedImage' if self.depth_png else 'sensor_msgs/Image')
        self.color = Subscriber(m, R1['color'], 'sensor_msgs/CompressedImage')
        self.pub = {k: self.create_publisher(Image if 'info' not in k else CameraInfo, R2[k], 5)
                    for k in ('color', 'color_info', 'depth', 'depth_info')}
        self.sent = 0
        self.create_timer(1.0 / OUT['rate_hz'], self.tick)
        self.create_timer(10.0, self.report)
        self.get_logger().info(f'bridging {R1["depth"]} + {R1["color"]} -> {R2["depth"]} + {R2["color"]} '
                               f'at {OUT["width"]}x{OUT["height"]}, {OUT["rate_hz"]} Hz')

    def register(self, d):
        """Depth image (mm, depth camera view) -> depth image in the colour camera's view."""
        z = d[::2, ::2].astype(np.float32)
        ok = (z > OUT['min_depth_m'] * 1000) & (z < OUT['max_depth_m'] * 1000)
        z = z[ok]
        p = np.stack([self.rx[ok] * z, self.ry[ok] * z, z]) - self.t[:, None]
        x, y, zc = self.Rt @ p
        K = self.K
        uc = np.round(K[0] * x / zc + K[2]).astype(np.int32)
        vc = np.round(K[4] * y / zc + K[5]).astype(np.int32)
        inside = (uc >= 0) & (uc < OUT['width']) & (vc >= 0) & (vc < OUT['height']) & (zc > 0)
        uc, vc, zc = uc[inside], vc[inside], zc[inside]
        order = np.argsort(-zc)                     # far first, so nearer points overwrite
        out = np.zeros((OUT['height'], OUT['width']), np.uint16)
        out[vc[order], uc[order]] = zc[order].astype(np.uint16)
        return out

    def tick(self):
        dm, cm = self.depth.latest, self.color.latest
        if dm is None or cm is None:
            return
        if self.depth_png:      # compressedDepth = 12-byte config header + 16-bit PNG
            d = cv2.imdecode(np.frombuffer(dm['data'][12:], np.uint8), cv2.IMREAD_UNCHANGED)
        else:
            d = np.frombuffer(dm['data'], np.uint16).reshape(dm['height'], dm['step'] // 2)[:, :dm['width']]
        if d is None or d.dtype != np.uint16 or d.shape != (SRC_H, SRC_W):
            return
        c = cv2.imdecode(np.frombuffer(cm['data'], np.uint8), cv2.IMREAD_COLOR)
        if c is None:
            return
        c = cv2.resize(c, (OUT['width'], OUT['height']), interpolation=cv2.INTER_AREA)
        reg = self.register(d)
        stamp = self.get_clock().now().to_msg()     # one stamp for both, so exact sync works
        for key, img, enc, step in (('color', c, 'bgr8', 3), ('depth', reg, '16UC1', 2)):
            m = Image()
            m.header.stamp, m.header.frame_id = stamp, R2['frame_id']
            m.height, m.width, m.encoding, m.step = OUT['height'], OUT['width'], enc, OUT['width'] * step
            m.data = img.tobytes()
            self.pub[key].publish(m)
            info = CameraInfo()
            info.header = m.header
            info.height, info.width = OUT['height'], OUT['width']
            info.distortion_model, info.d = 'plumb_bob', [0.0] * 5
            info.k = self.K
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [self.K[0], 0.0, self.K[2], 0.0, 0.0, self.K[4], self.K[5], 0.0, 0.0, 0.0, 1.0, 0.0]
            self.pub[key + '_info'].publish(info)
        self.sent += 1

    def report(self):
        self.get_logger().info(f'in: depth {self.depth.hz()} Hz, colour {self.color.hz()} Hz | '
                               f'out: {self.sent / 10:.1f} Hz' +
                               (f' | {self.depth.error or self.color.error}' if self.depth.error or self.color.error else ''))
        self.sent = 0


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, signal.default_int_handler)
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
