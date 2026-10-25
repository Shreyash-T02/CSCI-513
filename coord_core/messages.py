"""The two message types cars exchange (INTERFACES.md §2).

`CarState` is broadcast periodically and best effort. `LockMsg` carries the lease-lock
protocol. In ROS 2 the same fields live in coord_msgs/CarState.msg and LockMsg.msg.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from enum import Enum
from typing import Any

BROADCAST = -1


@dataclass(frozen=True)
class CarState:
    car_id: int
    seq: int                       # increments every message
    stamp: float                   # time the state was measured, not sent
    p: tuple[float, float]         # abstract point Π(x) in the world frame
    v: tuple[float, float]         # velocity vector
    a_max: float                   # sender's acceleration bound, for r(τ)
    radius: float                  # footprint bounding-circle radius
    heading: float                 # informational only
    path_id: int
    s: float                       # arc length along path_id

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["type"] = "CarState"
        d["p"], d["v"] = list(self.p), list(self.v)
        return d


class LockKind(Enum):
    REQUEST = "REQUEST"
    ACK = "ACK"
    RELEASE = "RELEASE"


@dataclass(frozen=True)
class LockMsg:
    kind: LockKind
    region: int
    from_id: int
    to_id: int                     # BROADCAST for REQUEST and RELEASE; the requester for ACK
    epoch: int                     # requester's per-region epoch; an ACK echoes it
    eta_enter: float | None = None  # REQUEST only, frozen for the epoch
    eta_exit: float | None = None   # REQUEST only
    stamp: float = 0.0             # send time

    def __post_init__(self) -> None:
        if self.kind is LockKind.ACK and self.to_id < 0:
            raise ValueError("ACK needs a destination (to_id >= 0)")
        if self.kind is LockKind.REQUEST and (self.eta_enter is None or self.eta_exit is None):
            raise ValueError("REQUEST needs eta_enter and eta_exit")

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["type"] = "LockMsg"
        d["kind"] = self.kind.value
        return d


def from_dict(d: dict[str, Any]) -> CarState | LockMsg:
    d = dict(d)
    kind = d.pop("type")
    if kind == "CarState":
        d["p"], d["v"] = tuple(d["p"]), tuple(d["v"])
        return CarState(**d)
    if kind == "LockMsg":
        d["kind"] = LockKind(d["kind"])
        return LockMsg(**d)
    raise ValueError(f"unknown message type {kind!r}")
