"""Live CSCI-513 scenario runs for the dashboard: the team's fastsim world stepped in real time,
with car 0 either simulated (twin test) or the robot (robot test: real robot, or the --fake one).

Every car runs the team's own coord_core Agent (CBF filter + lease lock + latency margin); ghost
cars are fastsim bodies, messages cross the fastsim channel with the measured Nov 8 Wi-Fi delays.
In a robot test car 0's state comes from the robot's SLAM pose projected on its lane, and the
Agent's acceleration becomes a speed setpoint + lane keeping exactly as coord_ros/bridge.py does
for hw_adapter. Nothing in the team repo is changed: its modules are imported from the checkout.

Scenario frame: the scenario is anchored at the robot's start pose (car 0's start = where the
robot stands, facing its lane), so a test runs wherever there is free floor.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

from geometry import compose, inverse

LOCK_STATES = ("NONE", "IDLE", "WAITING_ACKS", "GRANTED", "INSIDE", "RELEASED")


def import_team(repo: Path):
    for p in (repo, repo / "ros2_ws" / "src" / "coord_ros"):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))


def clean(v):
    if hasattr(v, "item"):
        v = v.item()
    if isinstance(v, float) and (math.isnan(v) or math.isinf(v)):
        return None
    return v


class ScenarioRun:
    def __init__(self, repo: Path, scenario_file: str, variant: str = "full", delay: str = "const:0",
                 loss: str = "none", seed: int = 0, overrides: dict | None = None, robot_car0: bool = False,
                 caps: dict | None = None, async_mode: bool = True):
        import_team(repo)
        from coord_core.config import load_params
        from fastsim.scenarios import load_scenario
        from fastsim.world import World

        import yaml
        raw = yaml.safe_load(open(scenario_file)) if Path(str(scenario_file)).suffix else {}
        # Our scenario files may carry `params:` (e.g. lock.approach_horizon for the 2.7 m floor
        # projection); they override the team's config/params.yaml for this run only (file unchanged).
        self.params = load_params(overrides={**(raw.get("params") or {}), **(overrides or {})})
        self.sc = load_scenario(scenario_file)
        # Our scenario files may hold a ghost at its start until car 0 (the robot) has driven
        # `start_after_car0_s` metres along its lane. The team's loader ignores the key. That ties the
        # ghost's timing to the robot's real progress, so the ghost always asks for the lock first and is
        # still in the box when the robot reaches its line, however fast the real robot drives
        # (Nov 28: the robot reached its line at 35 s instead of 28 s and never stopped).
        # projection: [x0, y0, x1, y1] (scenario frame), the floor area a projector shows (page Top view)
        self.projection = raw.get("projection")
        # robot_waits_for: <ghost id>. The robot stands still at its line and its Agent is told it is just
        # outside the lock-request range until that ghost holds the lock; then it asks, waits for the ghost
        # to clear the box and goes. So a ghost always goes first and the robot never moves first (Nov 28).
        self.robot_waits_for = raw.get("robot_waits_for")
        self._hold0 = self.robot_waits_for is not None
        self.hold = {int(c["id"]): float(c["start_after_car0_s"]) for c in raw.get("cars", [])
                     if c.get("start_after_car0_s") is not None and int(c["id"]) != 0}
        self.variant = variant
        # async_mode: every car steps at its own random clock offset in [0, dt) (the team's World option).
        # Without it all agents step in lockstep, symmetric cars compute identical ETAs and the lock's
        # tie-break (lowest car id) always picks car 0, the real robot (Nov 28 hardware-bias audit).
        self.seed = seed
        self.w = World(self.sc, self.params, variant=variant, seed=seed, delay=delay, loss=loss,
                       async_mode=async_mode)
        self.dt = self.params.dt
        self.k = 0
        self.n_steps = int(round(self.sc.duration / self.dt))
        self.robot = robot_car0
        self.caps = caps or {"v": 0.25, "lateral": 0.1, "yaw_rate": 1.0}
        self.done = False
        self.ids = sorted(self.w.bodies)
        c0 = next(c for c in self.sc.cars if c.id == 0)
        self.path0 = self.sc.paths[c0.path]
        if self._hold0:
            from coord_core.agent import OwnState
            self._OwnState = OwnState
            self._s_hold0 = (self.sc.regions[0].s_stop(self.path0.id)
                             - self.params.lock.approach_horizon - 0.1)   # just outside the request range
        x0, y0 = self.path0.pos(c0.s0)
        self.start0 = (x0, y0, self.path0.heading(c0.s0))      # car 0's start pose, scenario frame
        self.frames = []                                       # replay: [t, [[x, y, yaw, lock], ...]]
        self.last = {}
        if robot_car0:
            from coord_ros.bridge import LaneTracker, VelocityEstimator, lane_keeping
            self.tracker = LaneTracker(self.path0)
            v = self.params.vehicle
            self.vel = VelocityEstimator(window=0.2, a_max=2 * max(v.a_max, v.a_brake), jump=0.01)
            self.lane_keeping = lane_keeping

    # ---------------------------------------------------------------- geometry for the page
    def geometry(self):
        paths = {k: [list(map(float, xy)) for xy in p.points] for k, p in self.sc.paths.items()}
        stops = []
        for r in self.sc.regions:
            for c in self.sc.cars:
                if r.crosses(c.path):
                    p = self.sc.paths[c.path]
                    s = r.s_stop(c.path)
                    stops.append({"car": c.id, "region": r.id, "xy": list(p.pos(s)), "yaw": p.heading(s)})
        return {"name": self.sc.name, "paths": paths, "boxes": {k: list(b) for k, b in self.sc.boxes.items()},
                "stops": stops, "cars": [{"id": c.id, "path": c.path} for c in self.sc.cars],
                "radius": self.params.vehicle.radius, "start0": list(self.start0), "duration": self.sc.duration,
                "variant": self.variant, "robot": self.robot, "projection": self.projection}

    # ---------------------------------------------------------------- one control step
    def step(self, robot_pose=None, t_robot=None):
        """Advance one dt. robot_pose: car 0's pose in the scenario frame (robot test only).
        Returns (cars, twist): per-car state for the page, and the robot command (or None)."""
        w, p = self.w, self.params
        t = self.k * self.dt
        order = list(w.order_rng.permutation(self.ids))
        order.sort(key=lambda i: w.phase[i])
        accel, diags, twist = {}, {}, None
        own0 = e_lat = e_head = None
        if self._hold0 and self.last:            # release the robot once its ghost holds the lock
            g = next((c for c in self.last["cars"] if c["id"] == self.robot_waits_for), None)
            if g is not None and g["lock"] in ("GRANTED", "INSIDE", "RELEASED"):
                self._hold0 = False
        if self.robot and robot_pose is not None:
            x, y, yaw = robot_pose
            s, e_lat, e_head = self.tracker.locate(x, y, yaw)
            v = self.vel.update(t_robot if t_robot is not None else t, x, y, yaw)
            from coord_core.agent import OwnState
            own0 = OwnState(self.path0.id, s, max(v, 0.0), x, y, yaw, finished=s >= self.path0.length)
            b0 = w.bodies[0]
            b0.s, b0.v = s, max(v, 0.0)
            if s >= self.path0.length and not b0.finished:
                b0.finished = True
                w.log.finished_at[0] = t
        for i in order:
            t_i = t + w.phase[i]
            for dst, msgs in w.channel.deliver(t_i).items():
                w.inboxes[dst].extend(msgs)
            inbox, w.inboxes[i] = w.inboxes[i], []
            own = own0 if (i == 0 and own0 is not None) else w.own_state(i)
            if i == 0 and self._hold0:           # not asking yet: the ghost asks first
                own = self._OwnState(own.path_id, min(own.s, self._s_hold0), 0.0, own.x, own.y, own.yaw, False)
            u, outbox, diag = w.agents[i].step(t_i, own, inbox)
            for msg, dst in outbox:
                w.channel.send(msg, i, dst, t_i)
            accel[i], diags[i] = u[0], diag
            if i == 0 and own0 is not None:
                twist = (0.0, 0.0, 0.0) if self._hold0 else self._robot_twist(own0, u[0], e_lat, e_head)
        w._record(t, accel, diags)
        v = p.vehicle
        for i in self.ids:
            body = w.bodies[i]
            w.actuators[i].append(accel[i])
            applied = w.actuators[i].popleft()
            if body.finished or (i == 0 and self.robot):
                continue
            if i == 0 and self._hold0:           # the robot stands still until its ghost has the lock
                body.v = 0.0
                continue
            if i in self.hold:                   # parked until the robot passes its trigger point
                if w.bodies[0].s < self.hold[i]:
                    body.v = 0.0
                    continue
                del self.hold[i]
            body.integrate(applied, self.dt, v.a_max, v.a_brake, v.v_max)
            if body.s >= body.path.length:
                body.finished = True
                w.log.finished_at[i] = t + self.dt
        self.k += 1
        if self.k >= self.n_steps or all(b.finished for b in w.bodies.values()):
            self.done = True
        cars = self._cars(t, diags, robot_pose)
        if self.k % max(1, int(round(0.2 / self.dt))) == 0 or self.done:
            self.frames.append([round(t, 2), [[c["x"], c["y"], c["yaw"], c["lock"]] for c in cars]])
        self.last = {"t": t, "cars": cars}
        return cars, twist

    def _robot_twist(self, own, a, e_lat, e_head):
        """Agent acceleration -> (vx, vy, wz) for the robot, as coord_ros/bridge.py AgentRunner does."""
        p, ag = self.params, self.w.agents[0]
        in_flight = list(ag.in_flight) if ag.delay_steps else [a]
        speed = min(max(own.v + p.dt * sum(in_flight), 0.0), p.vehicle.v_max)
        if own.finished:
            return 0.0, 0.0, 0.0
        lat, yaw_rate, _ = self.lane_keeping(e_lat, e_head, p.vehicle.drive, own.v, p.vehicle.wheelbase)
        c = self.caps
        clamp = lambda v, m: max(-m, min(m, v))
        return min(speed, c["v"]), clamp(lat, c["lateral"]), clamp(yaw_rate, c["yaw_rate"])

    def _cars(self, t, diags, robot_pose):
        region0 = self.sc.regions[0].id if self.sc.regions else None
        out = []
        for i in self.ids:
            b = self.w.bodies[i]
            if i == 0 and self.robot and robot_pose is not None:
                x, y, yaw = robot_pose
            else:
                (x, y), yaw = b.xy, b.yaw
            d = diags[i]
            out.append({"id": i, "x": round(float(x), 3), "y": round(float(y), 3), "yaw": round(float(yaw), 3),
                        "s": round(float(b.s), 2), "v": round(float(b.v), 3), "finished": bool(b.finished),
                        "lock": d["lock"]["regions"].get(region0, {}).get("state", "NONE"),
                        "fail_safe": bool(d["lock"]["fail_safe"]), "cbf": str(d["cbf"]),
                        "min_h": clean(d["min_h"])})
        return out

    # ---------------------------------------------------------------- result
    def result(self):
        from fastsim.metrics import compute
        m = {k: clean(x) for k, x in compute(self.w.log).items() if not isinstance(x, (dict, list))}
        ok = (not m.get("collisions") and not m.get("violations") and not m.get("mutex_violations")
              and not m.get("deadlock") and m.get("all_finished", True) is not False)
        checks = [("no collision", not m.get("collisions")), ("no barrier violation (h >= 0)", not m.get("violations")),
                  ("one car in the box at a time", not m.get("mutex_violations")),
                  ("no deadlock", not m.get("deadlock")), ("every car finished", m.get("all_finished", True) is not False)]
        order = sorted(self.w.log.finished_at.items(), key=lambda kv: kv[1])
        return {"scenario": self.sc.name, "variant": self.variant, "robot": self.robot, "pass": bool(ok),
                "checks": [{"name": n, "ok": bool(o)} for n, o in checks], "metrics": m,
                "finish_s": {str(k): round(v, 2) for k, v in self.w.log.finished_at.items()},
                "order": [k for k, _ in order], "steps": self.k}


# -------------------------------------------------------------------- free-space check
def car0_samples(path, s0, step=0.05):
    s = np.arange(s0, path.length + 1e-9, step)
    return np.array([path.pos(v) for v in s])


def clearance(samples_scen, start0, scan_xy, radius, margin, rotate=0.0):
    """Is car 0's lane free? samples_scen: car 0's path points (scenario frame); scan_xy: lidar points
    in the robot frame (x ahead, y left). The robot stands at start0 facing the lane; `rotate`
    turns the scenario about the robot (the robot would turn by that angle first).
    Returns (ok, blocked points in the robot frame, path points in the robot frame)."""
    inv = inverse(start0)
    c, s = math.cos(rotate), math.sin(rotate)
    pts = []
    for x, y in samples_scen:
        rx, ry, _ = compose(inv, (x, y, 0.0))
        pts.append((c * rx - s * ry, s * rx + c * ry))
    pts = np.array(pts) if pts else np.zeros((0, 2))
    scan = np.asarray(scan_xy, dtype=float).reshape(-1, 2)
    if not len(scan) or not len(pts):
        return True, [], pts.tolist()
    reach = radius + margin
    d = np.hypot(scan[:, None, 0] - pts[None, :, 0], scan[:, None, 1] - pts[None, :, 1]).min(axis=1)
    blocked = scan[d < reach]
    return len(blocked) == 0, np.round(blocked, 3).tolist(), np.round(pts, 3).tolist()


def best_rotation(samples_scen, start0, scan_xy, radius, margin, step_deg=15):
    """Smallest turn (deg) of the scenario about the robot that leaves car 0's lane free, or None."""
    for k in range(0, 181, step_deg):
        for sgn in ((1,) if k in (0, 180) else (1, -1)):
            ok, _, _ = clearance(samples_scen, start0, scan_xy, radius, margin, math.radians(sgn * k))
            if ok:
                return sgn * k
    return None
