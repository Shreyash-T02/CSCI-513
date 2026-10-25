"""Nominal controller: track the lane at the desired speed. Knows nothing about safety."""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from coord_core.config import Params


class NominalController:
    def __init__(self, v_des: float, params: Params, gain: float = 2.0):
        self.v_des = min(v_des, params.vehicle.v_max)
        self.gain = gain
        self.a_max = params.vehicle.a_max
        self.a_brake = params.vehicle.a_brake

    def __call__(self, v: float) -> tuple[float, float]:
        """Return u_nom = (accel, steer). Stage 1 follows the path, so steer is 0."""
        a = self.gain * (self.v_des - v)
        return (max(-self.a_brake, min(self.a_max, a)), 0.0)
