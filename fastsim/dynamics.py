"""Paths and the Stage 1 vehicle model: a double integrator along each car's path.

The geometry is 2-D (positions come from the path polyline) and the dynamics are 1-D
(state s, v; input acceleration). It fits both drives in `vehicle.drive`, because cars
only move along their lane. Stage 2 adds a model per drive: holonomic kinematics for
mecanum (JetAuto), a kinematic bicycle for Ackermann (JetAcker).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


class Path:
    """Polyline parameterized by arc length s. Extrapolates linearly past either end."""

    def __init__(self, path_id: int, points: list[tuple[float, float]]):
        self.id = path_id
        self.points = np.asarray(points, dtype=float)
        seg = np.diff(self.points, axis=0)
        self.seg_len = np.hypot(seg[:, 0], seg[:, 1])
        self.cum = np.concatenate([[0.0], np.cumsum(self.seg_len)])
        self.length = float(self.cum[-1])
        self.dirs = seg / self.seg_len[:, None]

    def _segment(self, s: float) -> int:
        return int(min(max(np.searchsorted(self.cum, s, side="right") - 1, 0),
                       len(self.seg_len) - 1))

    def pos(self, s: float) -> tuple[float, float]:
        k = self._segment(s)
        x, y = self.points[k] + self.dirs[k] * (s - self.cum[k])
        return float(x), float(y)

    def heading(self, s: float) -> float:
        dx, dy = self.dirs[self._segment(s)]
        return math.atan2(dy, dx)

    def interval_in_box(self, box: tuple[float, float, float, float],
                        step: float = 0.005) -> tuple[float, float] | None:
        """[s_enter, s_exit] where the path is inside the axis-aligned box, if any."""
        xmin, ymin, xmax, ymax = box
        s = np.arange(0.0, self.length + step, step)
        xy = np.array([self.pos(v) for v in s])
        inside = ((xy[:, 0] >= xmin) & (xy[:, 0] <= xmax)
                  & (xy[:, 1] >= ymin) & (xy[:, 1] <= ymax))
        if not inside.any():
            return None
        idx = np.flatnonzero(inside)
        return float(s[idx[0]]), float(s[idx[-1]])


@dataclass
class CarBody:
    """True state of one car, owned by the world. Agents never see other cars' bodies."""
    car_id: int
    path: Path
    s: float
    v: float
    radius: float
    finished: bool = False

    @property
    def xy(self) -> tuple[float, float]:
        return self.path.pos(self.s)

    @property
    def yaw(self) -> float:
        return self.path.heading(self.s)

    def integrate(self, a: float, dt: float, a_max: float, a_brake: float,
                  v_max: float) -> None:
        a = max(-a_brake, min(a_max, a))
        v_new = v_max if self.v + a * dt > v_max else self.v + a * dt
        if v_new < 0.0:                       # stops within the step; never reverses
            t_stop = self.v / -a
            self.s += self.v * t_stop / 2.0
            self.v = 0.0
            return
        self.s += (self.v + v_new) / 2.0 * dt
        self.v = v_new
