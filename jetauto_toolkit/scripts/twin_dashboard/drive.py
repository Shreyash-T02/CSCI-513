"""Keyboard driving with safety: dead-man, speed caps, timeout, lidar stop, arm and E-STOP.

Pure Python, unit tested. The page sends the held keys as a velocity request about 10x per
second; when requests stop for `timeout_s` (keys released, tab closed, Wi-Fi drop) the output
is zero. Only an armed guard in Drive mode lets a command reach the real robot.
"""
from __future__ import annotations

import math

MODES = ("sim", "mirror", "drive")


class DriveGuard:
    def __init__(self, cfg):
        self.c = cfg
        self.mode = cfg["start_mode"] if cfg["start_mode"] in MODES else "sim"
        self.armed = False
        self.estop = False
        self.req = (0.0, 0.0, 0.0)
        self.t_req = -math.inf
        self.reason = ""

    # -- inputs
    def request(self, t: float, vx: float, vy: float, wz: float, slow: bool = False) -> None:
        k = self.c["slow_factor"] if slow else 1.0
        clamp = lambda v, m: max(-m, min(m, float(v)))
        self.req = (clamp(vx, self.c["max_linear"] * k), clamp(vy, self.c["max_lateral"] * k),
                    clamp(wz, self.c["max_angular"] * k))
        self.t_req = t

    def set_mode(self, mode: str) -> None:
        if mode in MODES:
            self.mode = mode
            if mode != "drive":
                self.armed = False

    def arm(self, on: bool) -> bool:
        """Arming needs Drive mode and no latched E-STOP."""
        self.armed = bool(on) and self.mode == "drive" and not self.estop
        return self.armed

    def trigger_estop(self) -> None:
        self.estop, self.armed, self.req = True, False, (0.0, 0.0, 0.0)

    def reset_estop(self) -> None:
        self.estop = False

    # -- outputs
    def command(self, t: float, scan_xy=None):
        """(vx, vy, wz) for the twin, with the reason when something was zeroed."""
        if self.estop:
            self.reason = "E-STOP"
            return 0.0, 0.0, 0.0
        if self.mode == "mirror":
            self.reason = ""
            return 0.0, 0.0, 0.0
        if t - self.t_req > self.c["timeout_s"]:
            self.reason = "" if self.req == (0.0, 0.0, 0.0) else "keys released / timeout"
            return 0.0, 0.0, 0.0
        vx, vy, wz = self.req
        self.reason = ""
        if scan_xy is not None and (vx or vy) and self.c.get("lidar_stop", True):
            hit = blocked(scan_xy, vx, vy, self.c["stop_distance_m"], self.c["stop_half_width_m"],
                          self.c.get("body_half_length_m", 0.0), self.c.get("body_half_width_m", 0.0))
            if hit is not None:
                self.reason = f"lidar stop: obstacle {hit:.2f} m ahead in the travel direction"
                vx = vy = 0.0
        return vx, vy, wz

    def real_command(self, t: float, scan_xy=None):
        """What goes to /controller/cmd_vel, or None when the real robot must not be commanded."""
        if self.mode != "drive" or not self.armed:
            return None
        return self.command(t, scan_xy)


def blocked(scan_xy, vx: float, vy: float, dist: float, half_width: float,
            body_half_length: float = 0.0, body_half_width: float = 0.0):
    """Distance to the nearest lidar point (robot frame, x ahead, y left) inside the corridor
    of length `dist` and half-width `half_width` along the travel direction, or None.
    Points level with the robot's own body (closer than its front edge in the travel direction:
    a person or a stand beside it) are not ahead of it and are ignored (Nov 29: "obstacle 0.00 m")."""
    n = math.hypot(vx, vy)
    if n < 1e-6:
        return None
    dx, dy = vx / n, vy / n
    front = abs(dx) * body_half_length + abs(dy) * body_half_width
    best = None
    for x, y in scan_xy:
        along = x * dx + y * dy
        if front < along <= dist and along > 0.0 and abs(-x * dy + y * dx) <= half_width:
            best = along if best is None else min(best, along)
    return best
