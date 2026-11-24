#!/usr/bin/env python3
"""Simplest Xbox driving: reads the joystick directly and publishes /controller/cmd_vel.

Run:  python3 drive_simple.py
Starts the robot base if it isn't running. Settings: drive_simple.yaml.
Hold LB + left stick = drive/strafe, right stick = turn. B = stop. Ctrl+C = quit.
Every button/stick change is printed so you can see what the controller sends.
"""
import os
import select
import signal
import struct
import subprocess
import sys
import time

# Load ROS automatically if this terminal hasn't sourced it.
try:
    import rclpy
except ImportError:
    if os.environ.get('DRIVE_SIMPLE_REEXEC'):
        sys.exit('rclpy still missing after sourcing ~/ros2_ws/.robotrc')
    os.environ['DRIVE_SIMPLE_REEXEC'] = '1'
    cmd = 'source ~/ros2_ws/.robotrc >/dev/null 2>&1; exec python3 "$0" "$@"'
    os.execvp('bash', ['bash', '-c', cmd, os.path.abspath(__file__)] + sys.argv[1:])
import yaml
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist

CMD_TOPIC = '/controller/cmd_vel'
BASE_CMD = ['ros2', 'launch', 'controller', 'controller.launch.py']
BUTTONS = {0: 'A', 1: 'B', 3: 'X', 4: 'Y', 6: 'LB', 7: 'RB', 10: 'Back', 11: 'Start', 12: 'Xbox',
           13: 'LStick', 14: 'RStick'}
AXES = {0: 'LeftX', 1: 'LeftY', 2: 'RightX', 3: 'RightY', 4: 'RT', 5: 'LT', 6: 'DpadX', 7: 'DpadY'}


def wait_for_base(node, pub, sec):
    end = time.time() + sec
    while time.time() < end:
        if pub.get_subscription_count() > 0:
            return True
        rclpy.spin_once(node, timeout_sec=0.2)
    return False


def main():
    cfg_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'drive_simple.yaml')
    with open(cfg_path) as f:
        cfg = yaml.safe_load(f)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # so the final stop still goes out
    node = rclpy.create_node('drive_simple')
    pub = node.create_publisher(Twist, CMD_TOPIC, 1)

    base = None
    if not wait_for_base(node, pub, 3.0):
        if not cfg['start_base']:
            print(f'Nothing is listening on {CMD_TOPIC}. Start the base: {" ".join(BASE_CMD)}')
        else:
            print(f'Robot base not running, starting it: {" ".join(BASE_CMD)}')
            base = subprocess.Popen(BASE_CMD, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                    start_new_session=True)
            if wait_for_base(node, pub, 30.0):
                print('Robot base is up.')
            else:
                print(f'WARNING: base still not listening on {CMD_TOPIC}; the robot will not move.')
    else:
        print('Robot base is running.')

    js = open(cfg['device'], 'rb')
    print(f'Opened {cfg["device"]}. Hold LB + left stick to drive. Ctrl+C to quit.')
    buttons, axes = {}, {}
    last_print = 0.0
    try:
        while True:
            # Read whatever events arrived (sticks only send events when they move).
            while select.select([js], [], [], 0.05)[0]:
                _, value, kind, num = struct.unpack('IhBB', js.read(8))
                init = kind & 0x80
                kind &= 0x7f
                if kind == 1:
                    buttons[num] = value
                    if not init:
                        print(f'button {num} ({BUTTONS.get(num, "?")}) {"pressed" if value else "released"}')
                elif kind == 2:
                    old = axes.get(num, 0.0)
                    axes[num] = value / 32767.0
                    if not init and abs(axes[num] - old) > 0.25:
                        print(f'axis {num} ({AXES.get(num, "?")}) = {axes[num]:+.2f}')

            stick = lambda i: 0.0 if abs(axes.get(i, 0.0)) < cfg['deadzone'] else axes[i]
            t = Twist()
            if buttons.get(cfg['button_deadman']) and not buttons.get(cfg['button_stop']):
                t.linear.x = -stick(cfg['axis_forward']) * cfg['speed']   # stick up is negative
                t.linear.y = -stick(cfg['axis_strafe']) * cfg['speed']    # stick left is negative
                t.angular.z = -stick(cfg['axis_turn']) * cfg['turn']
            pub.publish(t)
            if (t.linear.x or t.linear.y or t.angular.z) and time.time() - last_print > 0.5:
                print(f'  drive x={t.linear.x:+.2f} y={t.linear.y:+.2f} turn={t.angular.z:+.2f}')
                last_print = time.time()
    except KeyboardInterrupt:
        pass
    except OSError as e:
        print(f'Controller lost: {e}')
    finally:
        for _ in range(5):
            pub.publish(Twist())
            time.sleep(0.02)
        print('Stopped.')
        node.destroy_node()
        rclpy.try_shutdown()
        if base:
            print('Stopping robot base.')
            os.killpg(base.pid, signal.SIGINT)
            base.wait(timeout=15)


if __name__ == '__main__':
    main()
