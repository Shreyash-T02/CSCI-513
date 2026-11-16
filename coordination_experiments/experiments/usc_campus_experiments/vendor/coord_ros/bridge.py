"""ROS-free logic behind the coord_ros nodes, so it can be unit-tested without ROS.

- Conversions between coord_core dataclasses and coord_msgs messages (duck-typed: any
  object with the right attributes works, which is how the tests run without ROS).
- `LaneTracker`: project a measured pose onto the car's lane path.
- `VelocityEstimator`: forward speed from successive poses (the JetAuto's odometry topics
  only echo the command, so speed must come from the pose).
- `AgentRunner`: the concurrency core of coord_agent (ARCHITECTURE.md §6).
- `HwAdapterCore`: DriveCmd -> robot velocity command, with clamps and a watchdog.
"""

from __future__ import annotations

import math
import threading
from collections import deque
from dataclasses import dataclass

import numpy as np

from coord_core.agent import Agent, OwnState
from coord_core.messages import CarState, LockKind, LockMsg

NAN = float("nan")
KINDS = (LockKind.REQUEST, LockKind.ACK, LockKind.RELEASE)   # index = coord_msgs constant


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_of_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def quat_of_yaw(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


# --- message conversions ---------------------------------------------------------------

def carstate_to_ros(cs: CarState, msg):
    msg.car_id, msg.seq, msg.stamp = cs.car_id, cs.seq, cs.stamp
    msg.p, msg.v = [float(cs.p[0]), float(cs.p[1])], [float(cs.v[0]), float(cs.v[1])]
    msg.a_max, msg.radius, msg.heading = cs.a_max, cs.radius, cs.heading
    msg.path_id, msg.s = cs.path_id, cs.s
    return msg


def carstate_from_ros(msg) -> CarState:
    return CarState(car_id=int(msg.car_id), seq=int(msg.seq), stamp=float(msg.stamp),
                    p=(float(msg.p[0]), float(msg.p[1])), v=(float(msg.v[0]), float(msg.v[1])),
                    a_max=float(msg.a_max), radius=float(msg.radius),
                    heading=float(msg.heading), path_id=int(msg.path_id), s=float(msg.s))


def lock_to_ros(lm: LockMsg, msg):
    msg.kind = KINDS.index(lm.kind)
    msg.region, msg.from_id, msg.to_id, msg.epoch = lm.region, lm.from_id, lm.to_id, lm.epoch
    msg.eta_enter = NAN if lm.eta_enter is None else float(lm.eta_enter)
    msg.eta_exit = NAN if lm.eta_exit is None else float(lm.eta_exit)
    msg.stamp = float(lm.stamp)
    return msg


def lock_from_ros(msg) -> LockMsg:
    opt = lambda x: None if math.isnan(x) else float(x)
    return LockMsg(kind=KINDS[int(msg.kind)], region=int(msg.region), from_id=int(msg.from_id),
                   to_id=int(msg.to_id), epoch=int(msg.epoch), eta_enter=opt(msg.eta_enter),
                   eta_exit=opt(msg.eta_exit), stamp=float(msg.stamp))


# --- own state from a measured pose --------------------------------------------------------

class LaneTracker:
    """Project (x, y) onto a lane polyline: arc length, signed lateral error, heading error."""

    def __init__(self, path):
        self.path = path

    def locate(self, x: float, y: float, yaw: float) -> tuple[float, float, float]:
        p = self.path
        a = p.points[:-1]
        d = p.dirs
        rel = np.array([x, y]) - a
        t = np.clip(np.einsum("ij,ij->i", rel, d), 0.0, p.seg_len)
        foot = a + d * t[:, None]
        k = int(np.argmin(np.hypot(*(np.array([x, y]) - foot).T)))
        s = float(p.cum[k] + t[k])
        # Past either end, extrapolate along the end segment so s keeps growing.
        if k == len(p.seg_len) - 1 or k == 0:
            s = float(p.cum[k] + np.dot(rel[k], d[k]))
        e_lat = float(d[k, 0] * rel[k, 1] - d[k, 1] * rel[k, 0])     # + = left of the lane
        return s, e_lat, wrap(yaw - math.atan2(d[k, 1], d[k, 0]))


class VelocityEstimator:
    """Forward speed from poses: displacement over a `window`, projected on the heading.

    Measured on the JetAuto's SLAM TF: consecutive poses can be 0.05 ms apart (map->odom
    and odom->base update separately) and SLAM corrections jump the pose by up to 4 cm.
    Differencing neighbours turns both into speed spikes, so the estimate uses the
    displacement over at least `window` seconds. Each new pose is compared with where the
    current estimate predicts the robot to be; a single step that lands more than
    `jump + a_max * dt^2` away is a SLAM correction, and the history is shifted by it
    instead of counting it as motion. A correction is one step: if the next step is off
    too, the estimate itself is wrong, so it re-anchors. Checks are off while the window
    fills (at start and after a re-anchor), since there is no estimate to compare with.
    """

    def __init__(self, window: float = 0.2, a_max: float = 3.0, jump: float = 0.01):
        self.window, self.a_max, self.jump = window, a_max, jump
        self._hist: deque[list[float]] = deque()      # [t, x, y]
        self.v = 0.0
        self.corrections = 0
        self._corrected_last = False
        self._settling = True

    def update(self, t: float, x: float, y: float, yaw: float) -> float:
        h = self._hist
        if h and not self._settling:
            t0, x0, y0 = h[-1]
            dt = max(t - t0, 0.0)
            ex = x - (x0 + self.v * math.cos(yaw) * dt)
            ey = y - (y0 + self.v * math.sin(yaw) * dt)
            off = math.hypot(ex, ey) > self.jump + self.a_max * dt * dt
            if off and not self._corrected_last:
                for p in h:                             # SLAM correction, not motion
                    p[1] += ex
                    p[2] += ey
                self.corrections += 1
                self._corrected_last = True
            elif off:
                h.clear()                               # persistent: re-anchor here
                self._settling, self._corrected_last = True, False
            else:
                self._corrected_last = False
        h.append([t, x, y])
        while len(h) > 2 and h[1][0] <= t - self.window:
            h.popleft()
        span = t - h[0][0]
        if span >= self.window / 2:
            dx, dy = x - h[0][1], y - h[0][2]
            self.v = (dx * math.cos(yaw) + dy * math.sin(yaw)) / span
            self._settling = False
        return self.v


def lane_keeping(e_lat: float, e_head: float, drive: str, v: float, wheelbase: float,
                 k_lat: float = 1.5, k_head: float = 2.0) -> tuple[float, float, float]:
    """(lateral_speed, yaw_rate, steer) that pull the car back onto its lane."""
    if drive == "mecanum":
        return -k_lat * e_lat, -k_head * e_head, 0.0
    # Ackermann: Stanley-style steer from heading and cross-track error.
    steer = -e_head - math.atan2(k_lat * e_lat, max(v, 0.1))
    yaw_rate = v * math.tan(steer) / wheelbase
    return 0.0, yaw_rate, steer


# --- the per-car runner (concurrency core) ----------------------------------------------------

@dataclass(frozen=True)
class DriveCommand:
    stamp: float
    accel: float
    speed: float
    lateral_speed: float
    yaw_rate: float
    steer: float


class AgentRunner:
    """Thread-safe shell around one `Agent` (ARCHITECTURE.md §6).

    Comm callbacks only append to the inbox and the odom callback only replaces the own
    state, each under one short lock. `tick` (the control timer) swaps both out under the
    lock and then runs the whole agent step, including the CBF, *outside* it, so a burst
    of messages never delays the control loop and the agent never sees a half-updated
    inbox. All coord_core state is touched by the control thread only.
    """

    def __init__(self, agent: Agent, path, params, k_lat: float = 1.5, k_head: float = 2.0):
        self.agent = agent
        self.params = params
        self.tracker = LaneTracker(path)
        self.k_lat, self.k_head = k_lat, k_head
        self._lock = threading.Lock()
        self._inbox: list = []
        self._own: tuple[OwnState, float, float] | None = None
        self.last_own: OwnState | None = None       # own state used by the latest tick

    def push(self, msg) -> None:
        with self._lock:
            self._inbox.append(msg)

    def set_pose(self, x: float, y: float, yaw: float, v: float,
                 stamp: float | None = None) -> OwnState:
        s, e_lat, e_head = self.tracker.locate(x, y, yaw)
        own = OwnState(self.agent.path_id, s, max(v, 0.0), x, y, yaw,
                       finished=s >= self.tracker.path.length, stamp=stamp)
        with self._lock:
            self._own = (own, e_lat, e_head)
        return own

    def tick(self, t: float):
        """One control step. Returns (DriveCommand, outbox, diag), or None before odom."""
        with self._lock:
            inbox, self._inbox = self._inbox, []
            snap = self._own
        if snap is None:
            for m in inbox:                       # keep messages until we can act on them
                self.push(m)
            return None
        own, e_lat, e_head = snap
        self.last_own = own
        if own.stamp is not None and (not math.isfinite(own.stamp)
                or t - own.stamp > self.params.rates.odom_timeout_s
                or own.stamp - t > self.params.network.clock_eps):
            self.agent.in_flight = deque([0.0] * self.agent.delay_steps)
            return DriveCommand(t, -self.params.vehicle.a_brake, 0.0, 0.0, 0.0, 0.0), [], {
                "lock": {"fail_safe": True, "regions": {}},
                "cbf": "STALE_ODOMETRY", "min_h": math.nan}
        (a, _), outbox, diag = self.agent.step(t, own, inbox)
        p = self.params
        dt = p.dt
        # Speed setpoint for velocity-controlled robots: what the speed will be once every
        # command still in flight (including this one) has acted, as the agent predicts.
        in_flight = list(self.agent.in_flight) if self.agent.delay_steps else [a]
        speed = min(max(own.v + dt * sum(in_flight), 0.0), p.vehicle.v_max)
        if own.finished:
            lat, yaw_rate, steer, speed = 0.0, 0.0, 0.0, 0.0
        else:
            lat, yaw_rate, steer = lane_keeping(e_lat, e_head, p.vehicle.drive, own.v,
                                                p.vehicle.wheelbase, self.k_lat, self.k_head)
        return DriveCommand(t, a, speed, lat, yaw_rate, steer), outbox, diag


# --- hardware adapter core ---------------------------------------------------------------------

def to_world(x: float, y: float, yaw: float, map_in_world: tuple[float, float, float]):
    """Apply the static world->map transform (tx, ty, tyaw) to a pose expressed in map."""
    tx, ty, th = map_in_world
    c, s = math.cos(th), math.sin(th)
    return tx + c * x - s * y, ty + s * x + c * y, wrap(yaw + th)


class HwAdapterCore:
    """DriveCmd -> (vx, vy, wz) for a velocity-controlled robot, with clamps and a watchdog.

    If no command arrived within `timeout` s, or the e-stop latched, the output is zero at
    once. Otherwise the forward setpoint may change by at most `accel` per second up and
    `decel` per second down: the Nov 8 test showed a step command makes the robot jolt at up
    to 3.7 m/s^2, more than peers assume for normal driving.
    """

    def __init__(self, v_max: float, lateral_max: float = 0.1, yaw_rate_max: float = 1.0,
                 timeout: float = 0.3, accel: float = math.inf, decel: float = math.inf):
        self.v_max, self.lateral_max, self.yaw_rate_max = v_max, lateral_max, yaw_rate_max
        self.timeout = timeout
        self.accel, self.decel = accel, decel
        self._cmd: DriveCommand | None = None
        self._t_cmd = -math.inf
        self._v_out, self._t_out = 0.0, None
        self.estop = False

    def on_cmd(self, t: float, cmd: DriveCommand) -> None:
        self._cmd, self._t_cmd = cmd, t

    def output(self, t: float) -> tuple[float, float, float]:
        dt = 0.0 if self._t_out is None else max(t - self._t_out, 0.0)
        self._t_out = t
        if self.estop or self._cmd is None or t - self._t_cmd > self.timeout:
            self._v_out = 0.0                     # safety stops are never rate limited
            return 0.0, 0.0, 0.0
        c = self._cmd
        clamp = lambda v, m: max(-m, min(m, v))
        target = min(max(c.speed, 0.0), self.v_max)
        self._v_out = min(max(target, self._v_out - self.decel * dt), self._v_out + self.accel * dt)
        return (self._v_out, clamp(c.lateral_speed, self.lateral_max),
                clamp(c.yaw_rate, self.yaw_rate_max))
