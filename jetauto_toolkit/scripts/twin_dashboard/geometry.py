"""2-D poses (x, y, yaw) and the twin <-> robot-map anchor. Pure Python, unit tested.

Anchoring: the user says "the robot is here, facing this way" on the campus. With the robot's
current pose P in its SLAM map frame and the clicked campus pose Q, the anchor is A = Q * P^-1,
so every later map pose M is drawn in the twin at A * M.
"""
from __future__ import annotations

import math


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    """a * b: pose b expressed in frame a, returned in a's parent frame."""
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return (ax + c * bx - s * by, ay + s * bx + c * by, wrap(at + bt))


def inverse(a):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return (-c * x - s * y, s * x - c * y, wrap(-t))


def anchor_from(robot_map_pose, twin_pose):
    """Anchor A with A * robot_map_pose == twin_pose."""
    return compose(twin_pose, inverse(robot_map_pose))


def body_to_world(yaw: float, vx: float, vy: float):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * vx - s * vy, s * vx + c * vy


def distance(a, b) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])
