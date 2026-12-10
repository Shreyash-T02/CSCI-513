#!/usr/bin/env python3
"""pygame driving app for the mecanum JetAuto -> /controller/cmd_vel.

Works alongside SLAM / navigation / RViz (it is a normal ROS 2 node).

Xbox controller (USB or Bluetooth):
    Hold LB = deadman (robot only moves while held)
    Left stick  = forward/back + strafe sideways
    Right stick = rotate
    RB          = turbo (x2)
Keyboard (click the window first; no deadman needed):
    W/S forward/back   A/D strafe   Q/E rotate   Shift turbo   Space stop
Esc or closing the window stops the robot and quits.

Safety: sends zero velocity when LB / keys are released, when the controller is
silent for 0.5 s, and on exit. Speeds: --max-linear (m/s), --max-angular (rad/s).
"""
import argparse
import math
import os
import time

os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT', '1')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')  # no sound used; avoids ALSA underrun spam
# SDL 2.0.20's built-in mapping for the Xbox Series pad over Bluetooth (firmware 5.x)
# is wrong: LB reads as BACK and RB as START, so the LB deadman never engaged.
# Correct mapping from the evdev layout (BTN_A..BTN_THUMBR = b0..b14, ABS_Z/RZ = right stick).
os.environ.setdefault('SDL_GAMECONTROLLERCONFIG',
                      '050000005e040000130b000009050000,Xbox Series X Controller,'
                      'a:b0,b:b1,x:b3,y:b4,leftshoulder:b6,rightshoulder:b7,back:b10,start:b11,'
                      'guide:b12,leftstick:b13,rightstick:b14,leftx:a0,lefty:a1,rightx:a2,righty:a3,'
                      'lefttrigger:a5,righttrigger:a4,dpup:h0.1,dpright:h0.2,dpdown:h0.4,dpleft:h0.8,'
                      'misc1:b15,platform:Linux,')
import pygame  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import UInt16  # noqa: E402

try:
    from pygame._sdl2 import controller as sdl_ctrl  # standard Xbox layout
except ImportError:
    sdl_ctrl = None

DEADZONE = 0.12
W, H = 640, 400


class Driver(Node):
    def __init__(self, args):
        super().__init__('drive_pygame')
        self.args = args
        self.pub = self.create_publisher(Twist, '/controller/cmd_vel', 1)
        self.battery_v = None
        self.odom = None
        self.scan_min = None
        self.create_subscription(UInt16, '/ros_robot_controller/battery', self.on_batt, 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_batt(self, m):
        self.battery_v = m.data / 1000.0

    def on_odom(self, m):
        self.odom = m

    def on_scan(self, m):
        v = [r for r in m.ranges if math.isfinite(r) and r > m.range_min]
        self.scan_min = min(v) if v else None

    def send(self, vx, vy, wz):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        self.pub.publish(t)


def dz(v):
    return 0.0 if abs(v) < DEADZONE else (v - math.copysign(DEADZONE, v)) / (1 - DEADZONE)


class Pad:
    """Xbox pad via SDL GameController (fixed button layout), else raw joystick."""

    def __init__(self):
        self.ctrl = self.joy = None
        self.name = 'none'
        self.refresh()

    def refresh(self):
        if self.ctrl or self.joy:
            return
        if sdl_ctrl:
            sdl_ctrl.init()
            for i in range(sdl_ctrl.get_count()):
                if sdl_ctrl.is_controller(i):
                    self.ctrl = sdl_ctrl.Controller(i)
                    self.name = self.ctrl.name
                    return
        pygame.joystick.init()
        if pygame.joystick.get_count():
            self.joy = pygame.joystick.Joystick(0)
            self.joy.init()
            self.name = self.joy.get_name() + ' (raw mapping)'

    def drop(self):
        self.ctrl = self.joy = None
        self.name = 'none'

    def read(self):
        """-> (connected, deadman, turbo, fwd, strafe, turn) with values in -1..1."""
        if self.ctrl:
            a = lambda k: self.ctrl.get_axis(k) / 32767.0
            b = self.ctrl.get_button
            return (True, b(pygame.CONTROLLER_BUTTON_LEFTSHOULDER),
                    b(pygame.CONTROLLER_BUTTON_RIGHTSHOULDER),
                    -dz(a(pygame.CONTROLLER_AXIS_LEFTY)), -dz(a(pygame.CONTROLLER_AXIS_LEFTX)),
                    -dz(a(pygame.CONTROLLER_AXIS_RIGHTX)))
        if self.joy:
            j = self.joy
            ax = lambda i: j.get_axis(i) if i < j.get_numaxes() else 0.0
            bt = lambda i: j.get_button(i) if i < j.get_numbuttons() else 0
            turn_axis = 3 if j.get_numaxes() >= 6 else 2
            return (True, bt(4), bt(5), -dz(ax(1)), -dz(ax(0)), -dz(ax(turn_axis)))
        return (False, False, False, 0.0, 0.0, 0.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--max-linear', type=float, default=0.25)
    ap.add_argument('--max-angular', type=float, default=0.9)
    args, _ = ap.parse_known_args()

    rclpy.init()
    node = Driver(args)
    pygame.init()
    screen = pygame.display.set_mode((W, H))
    pygame.display.set_caption('JetAuto Drive')
    font = pygame.font.SysFont('dejavusansmono', 18)
    big = pygame.font.SysFont('dejavusans', 26, bold=True)
    clock = pygame.time.Clock()
    pad = Pad()
    last_pad_check = 0.0
    was_moving = False
    running = True

    try:
        while running:
            for e in pygame.event.get():
                if e.type == pygame.QUIT or (e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE):
                    running = False
                elif e.type in (getattr(pygame, 'CONTROLLERDEVICEREMOVED', -1), pygame.JOYDEVICEREMOVED):
                    pad.drop()
                    node.send(0, 0, 0)
            if not (pad.ctrl or pad.joy) and time.time() - last_pad_check > 2:
                pad.refresh()
                last_pad_check = time.time()

            keys = pygame.key.get_pressed()
            kf = keys[pygame.K_w] - keys[pygame.K_s]
            ks = keys[pygame.K_a] - keys[pygame.K_d]
            kt = keys[pygame.K_q] - keys[pygame.K_e]
            kturbo = keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT]
            connected, deadman, turbo, f, s, t = pad.read()

            source = 'idle'
            if keys[pygame.K_SPACE]:
                f = s = t = 0.0
                source = 'STOP (space)'
            elif kf or ks or kt:
                f, s, t, turbo = kf, ks, kt, kturbo
                source = 'keyboard'
            elif connected and deadman:
                source = 'controller'
            else:
                f = s = t = 0.0
                if connected:
                    source = 'hold LB to drive'

            scale = 2.0 if turbo else 1.0
            vx = f * args.max_linear * scale
            vy = s * args.max_linear * scale
            wz = t * args.max_angular * scale
            moving = any(abs(v) > 1e-3 for v in (vx, vy, wz))
            if moving or was_moving:
                node.send(vx, vy, wz)  # also sends one zero when we stop
            was_moving = moving

            rclpy.spin_once(node, timeout_sec=0)

            # ---- draw ----
            screen.fill((24, 26, 30))
            col = (90, 200, 120) if moving else (200, 200, 200)
            screen.blit(big.render('MOVING' if moving else 'STOPPED', True, col), (20, 16))
            lines = [
                f'controller : {pad.name}',
                f'input      : {source}{"  TURBO" if turbo and moving else ""}',
                f'cmd_vel    : vx={vx:+.2f}  vy={vy:+.2f} m/s   wz={wz:+.2f} rad/s',
                f'battery    : {node.battery_v:.2f} V' if node.battery_v else 'battery    : (robot base not running?)',
                f'nearest obj: {node.scan_min:.2f} m' if node.scan_min else 'nearest obj: (lidar not running)',
            ]
            if node.odom:
                p = node.odom.pose.pose.position
                lines.append(f'odom       : x={p.x:+.2f}  y={p.y:+.2f} m')
            for i, ln in enumerate(lines):
                screen.blit(font.render(ln, True, (220, 220, 220)), (20, 62 + 26 * i))
            # stick widget
            cx, cy, r = W - 90, H - 90, 60
            pygame.draw.circle(screen, (70, 70, 80), (cx, cy), r, 2)
            pygame.draw.circle(screen, col, (int(cx - s * r), int(cy - f * r)), 10)
            pygame.draw.line(screen, (200, 160, 60), (cx, cy), (int(cx - t * r), cy), 3)
            help_ = 'LB+sticks drive | RB turbo | keys: WASD QE, Space stop | Esc quit'
            screen.blit(font.render(help_, True, (140, 140, 150)), (20, H - 30))
            pygame.display.flip()
            clock.tick(20)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            node.send(0, 0, 0)
            time.sleep(0.05)
        node.destroy_node()
        rclpy.try_shutdown()
        pygame.quit()
        print('Stopped.')


if __name__ == '__main__':
    main()
