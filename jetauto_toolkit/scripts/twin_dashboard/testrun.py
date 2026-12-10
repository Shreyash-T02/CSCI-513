"""CSCI-513 tests from the dashboard: choose a scenario, check the floor, press Start.

Flow: pre-flight -> free-space check of car 0's lane (real lidar in a robot test, MuJoCo ray casts
on the campus in a twin test) -> the scenario is anchored where the robot stands -> live run of
the team's CBF + lease-lock code (scenario_run.py) with every car drawn in the twin -> result.

Robot tests command the real robot (or the --fake one): Drive mode + Arm are required, and a
watchdog aborts with zero velocity on E-STOP, disarm, pose loss, an obstacle entering the lane,
a critical battery or the last page closing. Settings: `tests` in twin_dashboard.yaml.
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from geometry import compose, inverse
from scenario_run import ScenarioRun, best_rotation, car0_samples, clearance


def to_campus(C, x, y, yaw=0.0):
    return compose(C, (x, y, yaw))


class Tests:
    def __init__(self, app, cfg, toolkit: Path):
        self.app, self.c = app, cfg
        self.toolkit = toolkit
        self.repo = self._repo()
        self.robot_scen = toolkit / cfg["robot_scenarios"]
        self.state, self.reason = "idle", ""
        self.prep = None            # result of the last check
        self.run = None
        self.live = None            # latest cars (campus frame) for the page
        self.result = None
        self.thread = None
        self.stop_flag = False
        self.error = None if self.repo else "CSCI-513 code (coord_core, fastsim) not found"

    def _repo(self):
        cands = [os.environ.get("COORD_REPO"), self.toolkit.parent, self.toolkit / "CSCI-513-hil", self.toolkit / "CSCI-513"]
        for c in cands:
            if c and (Path(c) / "coord_core").is_dir() and (Path(c) / "fastsim").is_dir():
                return Path(c)
        return None

    @property
    def running(self):
        return self.state == "running"

    def scenario_file(self, name):
        f = self.robot_scen / f"{name}.yaml"
        return str(f) if f.exists() else name

    def overrides(self):
        return {"vehicle.v_max": float(self.c["v_max"])}

    def delay(self):
        d = self.c["delay"]
        return f"trace:{self.repo / d[6:]}" if d.startswith("trace:") and not d[6:].startswith("/") else d

    def view(self):
        return {"state": self.state, "reason": self.reason, "error": self.error,
                "scenarios": self.c["scenarios"], "variants": self.c["variants"],
                "sites": [s["name"] for s in self.c.get("sites", [])],
                "check_required": bool(self.c.get("check_space_required", True)),
                "prep": None if not self.prep else {k: self.prep[k] for k in
                        ("scenario", "variant", "source", "preflight", "clear", "blocked_n", "rotate_deg", "geometry")},
                "result": self.result and {k: v for k, v in self.result.items() if k != "frames"}}

    # ---------------------------------------------------------------- pre-flight + free-space check
    def preflight(self, source):
        a, items = self.app, []
        add = lambda name, ok, why="": items.append({"name": name, "ok": ok, "why": why})
        add("team code found", self.repo is not None, str(self.repo or "coord_core/fastsim missing"))
        if source == "twin":
            # without MuJoCo (robot) the simulation still runs; only the campus obstacle check is skipped
            add("MuJoCo twin running", True, "yes" if a.twin is not None else
                f"no: plain simulation, no campus obstacle check ({a.twin_error})")
            return items
        b = a.battery.view()
        add("battery above minimum", b["volts"] is None or b["volts"] >= self.c["min_battery_v"],
            f"{b['volts']} V (min {self.c['min_battery_v']} V)")
        for name in ("lidar", "pose"):
            r = a.src.rate(name)
            add(f"{name} live", r["age"] is not None and r["age"] < 1.0, f"{r['hz']} Hz")
        motors = a.checks.get("motors")
        add("motor driver up", motors is not False, "not checked in fake mode" if motors is None else "")
        add("no E-STOP latched", not (a.guard.estop or a.snap.get("estop")))
        pubs = [p for p in a.src.cmd_publishers() if not p.endswith("twin_dashboard")]
        add("nothing else drives the motors", not pubs, ", ".join(pubs))
        add("Drive mode + Armed (needed to start)", a.guard.mode == "drive" and a.guard.armed,
            "switch to Drive and tick Arm before Start")
        return items

    def check(self, scenario, variant, source, place=None):
        try:
            self._check(scenario, variant, source, place)
        except Exception as e:                  # show it on the page instead of dying in the thread
            import traceback
            traceback.print_exc()
            self.prep, self.state, self.reason = None, "idle", f"check space failed: {e!r}"
            self.app.ev("tests", "error", self.reason)

    def site(self, name):
        return next((s for s in self.c.get("sites", []) if s["name"] == name), None)

    def _check(self, scenario, variant, source, place=None):
        if self.running:
            return
        a = self.app
        try:
            run = ScenarioRun(self.repo, self.scenario_file(scenario), variant, self.delay(), "none", 0,
                              self.overrides(), robot_car0=(source == "robot"), async_mode=self.c.get("async_mode", True))
        except Exception as e:
            self.prep, self.state, self.reason = None, "idle", f"cannot load {scenario}: {e}"
            a.ev("tests", "error", self.reason)
            return
        pre = self.preflight(source)
        site = self.site(place) if source == "twin" else None
        # where car 0 starts = where the robot stands; scenario origin in campus coordinates
        if site is not None:
            # on the road: the scenario's conflict box sits on the intersection, lanes along the roads
            b = next(iter(run.sc.boxes.values()))
            centre = ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2, 0.0)
            C_site = compose((site["x"], site["y"], math.radians(site["yaw_deg"])), inverse(centre))
            here = compose(C_site, run.start0)
            if a.twin is not None:
                with a.lock:
                    a.twin.set_pose(here)
            map_start = None
        elif source == "twin":
            if a.twin is not None:
                here = a.twin.pose()
            else:                  # no twin: lay the scenario out from where the robot is drawn (or 0,0)
                rp = a.real_pose()
                here = compose(a.anchor, rp) if (rp is not None and a.anchor is not None) else (rp or (0.0, 0.0, 0.0))
            map_start = None
        else:
            rp = a.real_pose()
            if rp is None:
                self.prep, self.state, self.reason = None, "idle", "no robot pose: start relay_slam (Services)"
                a.ev("tests", "warn", self.reason)
                return
            rsite = self.site(self.c.get("robot_site") or "")
            if rsite is not None:
                # robot on the campus map: the scenario's box sits on that intersection and the robot's
                # SLAM pose is tied to its start there, so the laptop viewer draws it on the real road
                b = next(iter(run.sc.boxes.values()))
                centre = ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2, 0.0)
                here = compose(compose((rsite["x"], rsite["y"], math.radians(rsite["yaw_deg"])), inverse(centre)),
                               run.start0)
                a.set_anchor(here, why=f"(robot test placed at {rsite['name']})")
            else:
                if a.anchor is None:
                    a.set_anchor(why="(test: robot drawn where the twin is)")
                here = compose(a.anchor, rp)
            scan = a.src.scan_xy()
            map_start = rp
        C = compose(here, inverse(run.start0))
        geo = run.geometry()
        samples = car0_samples(run.path0, next(c for c in run.sc.cars if c.id == 0).s0)
        margin = self.c["margin_m"]
        hx, hy, hyaw = here
        cb, sb = math.cos(hyaw), math.sin(hyaw)
        if source == "twin" and a.twin is None:      # nothing to check against: plain simulation
            blocked_c, ok, rot, blocked = [], True, None, []
        elif site is not None:     # on the road: campus objects (stop-sign poles, kerbs) are only shown
            blocked_c, ok, rot, blocked = self.lanes_blocked(run, C, geo["radius"] + margin), True, None, []
        elif source == "twin":     # every car's lane against the campus (ghosts must not cross buildings)
            blocked_c = self.lanes_blocked(run, C, geo["radius"] + margin)
            ok = not blocked_c
            rot = None if ok else self.twin_rotation(run, here, geo["radius"] + margin)
            blocked = []
        else:                      # the robot's lane against the real lidar (ghosts are virtual)
            ok, blocked, _ = clearance(samples, run.start0, scan, geo["radius"], margin)
            rot = None if ok else best_rotation(samples, run.start0, scan, geo["radius"], margin)
            blocked_c = [[hx + cb * x - sb * y, hy + sb * x + cb * y] for x, y in blocked]
        geo_c = {
            "name": geo["name"], "radius": geo["radius"], "duration": geo["duration"],
            "cars": geo["cars"],
            "paths": {k: [list(to_campus(C, x, y)[:2]) for x, y in pts] for k, pts in geo["paths"].items()},
            "boxes": {k: [list(to_campus(C, x, y)[:2]) for x, y in ((b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3]))]
                      for k, b in geo["boxes"].items()},
            "stops": [dict(s, xy=list(to_campus(C, *s["xy"])[:2]), yaw=to_campus(C, *s["xy"], s["yaw"])[2]) for s in geo["stops"]],
            "zone": [list(to_campus(C, x, y)[:2]) for x, y in samples[::2]],
            "zone_half_width": geo["radius"] + margin,
            # the projected floor rectangle (corners in campus frame) when the scenario has one
            "frame": None if not geo.get("projection") else [list(to_campus(C, x, y)[:2]) for x, y in (
                (geo["projection"][0], geo["projection"][1]), (geo["projection"][2], geo["projection"][1]),
                (geo["projection"][2], geo["projection"][3]), (geo["projection"][0], geo["projection"][3]))],
            "blocked": [[round(x, 3), round(y, 3)] for x, y in blocked_c[:300]],
        }
        self.prep = {"scenario": scenario, "variant": variant, "source": source, "preflight": pre,
                     "clear": ok, "blocked_n": len(blocked_c), "rotate_deg": rot, "geometry": geo_c,
                     "C": C, "map_start": map_start, "start0": run.start0}
        ready = ok and all(i["ok"] for i in pre if not i["name"].startswith("Drive mode"))
        self.state = "ready" if ready else "blocked"
        what = "campus obstacles" if source == "twin" else "lidar points"
        self.reason = (f"on the road at {site['name']}" + (f" ({len(blocked_c)} lane points touch campus objects; twin only, the test runs)" if blocked_c else "")
                       if site is not None else
                       "simulation only, no campus check (no twin here)" if source == "twin" and a.twin is None
                       else "lanes clear" if ok else f"lane blocked by {len(blocked_c)} {what}"
                       + (f": turn {rot:+d} deg to fit" if rot is not None else ": no heading fits here"))
        self.result = None
        a.ev("tests", "info" if ok else "warn", f"{scenario} ({source}): {self.reason}",
             blocked=[[round(x, 2), round(y, 2)] for x, y in blocked_c[:5]])

    @staticmethod
    def _lane_points(run, C, half_width, step=0.1):
        """Every car's lane, densified, with both edges: campus-frame points."""
        pts = []
        for c in run.sc.cars:
            path = run.sc.paths[c.path]
            for s in np.arange(max(0.0, c.s0 - 0.3), path.length + 1e-9, step):
                x, y = path.pos(s)
                h = path.heading(s)
                for off in (-half_width, 0.0, half_width):
                    pts.append(to_campus(C, x - math.sin(h) * off, y + math.cos(h) * off)[:2])
        return np.array(pts)

    def lanes_blocked(self, run, C, half_width):
        pts = self._lane_points(run, C, half_width)
        occ = self.app.twin.occupied(pts)
        return np.round(pts[occ], 3).tolist()

    def twin_rotation(self, run, here, half_width):
        step = int(self.c["search_turn_deg"])
        for k in range(step, 181, step):
            for sgn in ((1,) if k == 180 else (1, -1)):
                h = (here[0], here[1], here[2] + math.radians(sgn * k))
                if not self.lanes_blocked(run, compose(h, inverse(run.start0)), half_width):
                    return sgn * k
        return None

    def find_space(self, scenario, variant):
        """Twin test: move the twin robot to the nearest spot + heading where every lane is free."""
        a = self.app
        if self.running or a.twin is None:
            return
        self.state, self.reason = "searching", "looking for free space on the campus..."
        run = ScenarioRun(self.repo, self.scenario_file(scenario), variant, "const:0", "none", 0, self.overrides())
        hw = run.params.vehicle.radius + self.c["margin_m"]
        x0, y0, yaw0 = a.twin.pose()
        R, st = self.c["search_radius_m"], self.c["search_step_m"]
        spots = sorted(((dx, dy) for dx in np.arange(-R, R + 1e-9, st) for dy in np.arange(-R, R + 1e-9, st)
                        if dx * dx + dy * dy <= R * R), key=lambda d: d[0] ** 2 + d[1] ** 2)
        turns = [0] + [sg * k for k in range(int(self.c["search_turn_deg"]), 181, int(self.c["search_turn_deg"])) for sg in (1, -1)]
        for dx, dy in spots:
            if a.twin.occupied([[x0 + dx, y0 + dy]])[0]:
                continue
            for k in turns:
                h = (x0 + dx, y0 + dy, yaw0 + math.radians(k))
                if not self.lanes_blocked(run, compose(h, inverse(run.start0)), hw):
                    with a.lock:
                        a.twin.set_pose(h)
                    a.ev("tests", "info", f"free space for {scenario}: {math.hypot(dx, dy):.1f} m away, turned {k:+d} deg")
                    self.check(scenario, variant, "twin")
                    return
        self.state, self.reason = "blocked", f"no free space for {scenario} within {R:.0f} m: Place robot elsewhere"
        a.ev("tests", "warn", self.reason)

    def rotate(self, deg):
        """Twin test: turn the twin robot by deg and check again."""
        a = self.app
        if self.running or not self.prep or a.twin is None or self.prep["source"] != "twin":
            return
        x, y, yaw = a.twin.pose()
        a.twin.set_pose((x, y, yaw + math.radians(deg)))
        self.check(self.prep["scenario"], self.prep["variant"], "twin")

    # ---------------------------------------------------------------- run
    def start(self, scenario=None, variant="full", source=None):
        a = self.app
        if self.running:
            return
        must_check = self.c.get("check_space_required", True)
        if not must_check and scenario and source:
            # no Check space needed: lay the scenario out from where the robot stands now
            p = self.prep
            rp = a.real_pose()
            stale = (not p or (p["scenario"], p["variant"], p["source"]) != (scenario, variant, source)
                     or (source == "robot" and (rp is None or not p["map_start"] or
                         math.hypot(rp[0] - p["map_start"][0], rp[1] - p["map_start"][1]) > 0.15)))
            if stale:
                self._check(scenario, variant, source)
        p = self.prep
        if not p:
            return
        if p["source"] == "robot":
            pre = self.preflight("robot")
            bad = [i["name"] for i in pre if not i["ok"]]
            if bad:
                a.ev("tests", "warn", f"not started: {', '.join(bad)}")
                return
            rp = a.real_pose()
            if rp is None or (must_check and p["map_start"] and
                              math.hypot(rp[0] - p["map_start"][0], rp[1] - p["map_start"][1]) > 0.15):
                a.ev("tests", "warn", "not started: the robot moved since the space check; check again")
                return
        if not p["clear"]:
            if must_check:
                a.ev("tests", "warn", "not started: the lane is not clear (check again after clearing or rotating)")
                return
            a.ev("tests", "warn", f"lane check: {self.reason} (ignored: tests.check_space_required is false)")
        caps = {"v": self.c["v_max"], "lateral": self.c["max_lateral"], "yaw_rate": self.c["max_yaw_rate"]}
        seed = self.c.get("seed")
        seed = int(seed) if seed is not None else int.from_bytes(os.urandom(4), "little")   # fresh per run
        self.run = ScenarioRun(self.repo, self.scenario_file(p["scenario"]), p["variant"], self.delay(), "none", seed,
                               self.overrides(), robot_car0=(p["source"] == "robot"), caps=caps,
                               async_mode=self.c.get("async_mode", True))
        self.T_map_scen = compose(p["map_start"], inverse(self.run.start0)) if p["map_start"] else None
        self.state, self.reason, self.result, self.stop_flag = "running", "", None, False
        self.started = datetime.now()
        a.ev("tests", "warn" if p["source"] == "robot" else "info",
             f"START {p['scenario']} / {p['variant']} ({'ROBOT moves' if p['source'] == 'robot' else 'twin simulation'})")
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def stop(self, why="stopped from the page"):
        if self.running:
            self.stop_flag = why

    def _watchdog(self, robot, t_last_pose):
        a = self.app
        if self.stop_flag:
            return self.stop_flag
        if a.guard.estop:
            return "E-STOP"
        if not a.clients:
            return "page disconnected"
        if not robot:
            return None
        if a.guard.mode != "drive" or not a.guard.armed:
            return "disarmed"
        b = a.battery.view()
        if b["volts"] is not None and b["volts"] < a.battery.c["critical_v"]:
            return f"battery critical {b['volts']} V"
        return None                     # a late pose pauses the test instead (see _loop)

    def _frozen(self, twist, pose, ref):
        """The robot has been commanded to move for frozen_s but its SLAM pose did not change."""
        if ref is None or time.monotonic() - ref[0] < self.c["frozen_s"]:
            return None
        moved = math.hypot(pose["x"] - ref[1], pose["y"] - ref[2])
        turned = abs(math.degrees(math.atan2(math.sin(pose["yaw"] - ref[3]), math.cos(pose["yaw"] - ref[3]))))
        if moved < self.c["frozen_move_m"] and turned < self.c["frozen_turn_deg"]:
            return (f"robot pose frozen: commanded to move for {self.c['frozen_s']} s but the SLAM pose moved "
                    f"{moved * 100:.1f} cm / {turned:.1f} deg (check odom -> base_footprint)")
        return None

    def _intrusion(self, pose_scen, s_now):
        """A lidar point on car 0's lane just ahead of the robot (robot frame check)."""
        run = self.run
        if not self.c.get("obstacle_hold", True):
            return None                          # tests.obstacle_hold: false, the space is kept clear by hand
        ahead = [run.path0.pos(s) for s in [s_now + 0.1 * i for i in range(1, int(self.c["intrusion_ahead_m"] / 0.1) + 1)]
                 if s <= run.path0.length]
        if not ahead:
            return None
        inv = inverse(pose_scen)
        lane = np.array([compose(inv, (x, y, 0.0))[:2] for x, y in ahead])
        scan = np.asarray(self.app.src.scan_xy(), dtype=float).reshape(-1, 2)
        front = float(self.app.guard.c.get("body_half_length_m", 0.0))
        scan = scan[scan[:, 0] > front]          # level with the robot's own body: not in the lane ahead
        if not len(scan):
            return None
        reach = run.params.vehicle.radius + self.c["intrusion_margin_m"]
        d = np.hypot(scan[:, None, 0] - lane[None, :, 0], scan[:, None, 1] - lane[None, :, 1]).min(axis=1)
        hit = scan[d < reach]
        return (round(float(hit[0, 0]), 2), round(float(hit[0, 1]), 2)) if len(hit) else None

    def _loop(self):
        a, run, p = self.app, self.run, self.prep
        robot = p["source"] == "robot"
        C = p["C"]
        speed = 1.0 if robot else float(self.c["sim_speed"])
        dt = run.dt
        nxt = time.monotonic()
        t_last_pose, last_stamp = time.monotonic(), None
        frozen_ref = None             # (t, x, y, yaw) when the robot was first commanded to move
        hold_since, self.holds, self.hold_s = None, 0, 0.0
        block_since = None            # when a real obstacle entered the lane ahead
        why = None
        try:
            while not run.done:
                nxt += dt / speed
                pose_scen = None
                if robot:
                    why = self._watchdog(True, t_last_pose)
                    if why:
                        break
                    # Late pose: hold the robot at zero and pause the whole scenario (ghosts too),
                    # resume when a fresh pose arrives; abort only after pose_timeout_s of that.
                    pose, now = a.snap.get("pose"), time.monotonic()
                    if pose is not None and pose["stamp"] != last_stamp:
                        last_stamp, t_last_pose = pose["stamp"], now
                    late = now - t_last_pose
                    if pose is None or pose["age"] > self.c["pose_hold_s"] or late > self.c["pose_hold_s"]:
                        a.src.send_twist(0.0, 0.0, 0.0)
                        frozen_ref = None
                        age = None if pose is None else round(pose["age"], 2)
                        if hold_since is None:
                            hold_since, self.holds = now, self.holds + 1
                            a.ev("tests", "warn", f"pose {age} s old: robot held at zero, scenario paused")
                        elif now - hold_since > self.c["pose_timeout_s"]:
                            why = f"pose lost for {now - hold_since:.1f} s (last pose {age} s old)"
                            break
                        with a.lock:
                            if self.live:
                                self.live = dict(self.live, paused=f"waiting for the robot pose ({age} s old)")
                        time.sleep(dt)
                        nxt = time.monotonic()
                        continue
                    if hold_since is not None:
                        self.hold_s += now - hold_since
                        a.ev("tests", "info", f"pose back after {now - hold_since:.2f} s: resumed")
                        hold_since = None
                    pose_scen = compose(inverse(self.T_map_scen), (pose["x"], pose["y"], pose["yaw"]))
                    hit = self._intrusion(pose_scen, run.w.bodies[0].s)
                    if hit:            # something real in the lane ahead: stop, wait, go on when it is gone
                        a.src.send_twist(0.0, 0.0, 0.0)
                        frozen_ref = None
                        if block_since is None:
                            block_since = now
                            a.ev("tests", "warn", f"obstacle in the lane at {hit} m (robot frame): robot held, scenario paused")
                        elif now - block_since > self.c["obstacle_timeout_s"]:
                            why = f"lane blocked for {now - block_since:.0f} s by an obstacle at {hit} m"
                            break
                        with a.lock:
                            if self.live:
                                self.live = dict(self.live, paused=f"obstacle in the lane at {hit} m")
                        time.sleep(dt)
                        nxt = time.monotonic()
                        continue
                    if block_since is not None:
                        a.ev("tests", "info", f"lane clear again after {now - block_since:.1f} s: resumed")
                        self.hold_s += now - block_since
                        block_since = None
                else:
                    why = self._watchdog(False, 0)
                    if why:
                        break
                cars, twist = run.step(pose_scen, time.monotonic())
                if robot:
                    why = self._frozen(twist, pose, frozen_ref)
                    if why:
                        break
                    moving = twist is not None and max(abs(twist[0]), abs(twist[1]), abs(twist[2])) > self.c["frozen_cmd_mps"]
                    if not moving:
                        frozen_ref = None
                    elif frozen_ref is None:
                        frozen_ref = (time.monotonic(), pose["x"], pose["y"], pose["yaw"])
                if robot and twist is not None:
                    a.src.send_twist(*twist)
                    a.battery.motors_active(time.monotonic())
                live = []
                for c in cars:
                    x, y, yaw = to_campus(C, c["x"], c["y"], c["yaw"])
                    live.append(dict(c, x=round(x, 3), y=round(y, 3), yaw=round(yaw, 3)))
                with a.lock:
                    if a.twin is not None:
                        a.twin.set_pose((live[0]["x"], live[0]["y"], live[0]["yaw"]))
                    self.live = {"t": round(run.k * dt, 2), "duration": run.sc.duration, "cars": live}
                time.sleep(max(0.0, nxt - time.monotonic()))
        except Exception as e:
            import traceback
            traceback.print_exc()
            why = f"test crashed: {e!r}"
        finally:
            if robot:
                for _ in range(3):
                    a.src.send_twist(0.0, 0.0, 0.0)
        self._finish(why)

    def _finish(self, why):
        a, run, p = self.app, self.run, self.prep
        try:
            self._write_result(why)
        except Exception as e:                  # never leave the page stuck on "Running…"
            self.state, self.reason = "aborted", why or f"result failed: {e!r}"
            a.ev("tests", "error", f"{p['scenario']} / {p['variant']}: stopped ({self.reason}); "
                 f"no result after {run.k} steps ({e!r})")

    def _write_result(self, why):
        a, run, p = self.app, self.run, self.prep
        if why:
            a.ev("tests", "warn", f"stopping {p['scenario']} at step {run.k}: {why}")
        if run.k == 0:                          # stopped before the first step: nothing to score
            raise RuntimeError("no steps recorded")
        res = run.result()
        res.update(source=p["source"], seed=run.seed, async_mode=self.c.get("async_mode", True), aborted=why, started=self.started.isoformat(timespec="seconds"),
                   frames=run.frames, C=p["C"], geometry=p["geometry"],
                   pose_holds=getattr(self, "holds", 0), pose_hold_s=round(getattr(self, "hold_s", 0.0), 2))
        if why:
            res["pass"] = False
        out = a.book.dir / "tests" / f"{self.started:%H%M%S}_{p['scenario']}_{p['variant']}_{p['source']}"
        out.mkdir(parents=True, exist_ok=True)
        (out / "result.json").write_text(json.dumps(res, default=str))
        first_bad = next((c["name"] for c in res["checks"] if not c["ok"]), None)
        m = res["metrics"]
        lines = [f"# {p['scenario']} / {p['variant']} ({p['source']})", "",
                 f"- Result: **{'PASS' if res['pass'] else 'FAIL'}**" + (f" (aborted: {why})" if why else ""),
                 f"- Started: {res['started']}, simulated {run.k * run.dt:.1f} s",
                 f"- Order through the box: {res['order']}, finish times: {res['finish_s']}",
                 f"- min h = {m.get('min_h')}, time to clear = {m.get('time_to_clear')}, max wait = {m.get('max_wait')}",
                 f"- First failed check: {first_bad or 'none'}", "", "| check | ok |", "|---|---|"]
        lines += [f"| {c['name']} | {'yes' if c['ok'] else 'NO'} |" for c in res["checks"]]
        (out / "summary.md").write_text("\n".join(lines) + "\n")
        res["folder"] = str(out)
        self.result = res
        self.state = "aborted" if why else "done"
        self.reason = why or ""
        a.ev("tests", "info" if res["pass"] else "warn",
             f"{'PASS' if res['pass'] else 'FAIL'} {p['scenario']} / {p['variant']}"
             + (f": aborted, {why}" if why else f" (order {res['order']}, min h {m.get('min_h')})"))
        a.push_result(res)
