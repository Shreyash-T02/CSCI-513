#!/usr/bin/env python3
"""JetAuto Mission Control: status bar, MuJoCo campus twin, keyboard driving, the robot's services
and its sensors, on one page (port 8092). Started by scripts/twin_dashboard.sh, which is the only
command to run: the services the robot needs (relay_slam.sh: motors, lidar, SLAM) start from here.

    python3 server.py            real robot (ROS 2 sourced)
    python3 server.py --fake     simulated robot, no ROS needed (laptop)

Safety: Sim-only is the start mode; the real robot only moves in Drive mode after Arm, while keys
are held (dead-man, timeout_s), within the yaml speed caps, and the lidar stop zeroes motion toward
nearby obstacles. E-STOP (Space or the red button) latches /estop and /car0/estop and sends zero.
Every exit path (disarm, mode change, page closed, Ctrl+C) sends a zero command.
Settings: twin_dashboard.yaml. Logs: <logging.root>/<time>_session/.
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import tornado.gen
import tornado.ioloop
import tornado.web
import tornado.websocket
import yaml

HERE = Path(__file__).resolve().parent
TOOLKIT = HERE.parents[1]
sys.path.insert(0, str(HERE))

from drive import DriveGuard  # noqa: E402
from geometry import anchor_from, compose, distance  # noqa: E402
from logbook import Logbook  # noqa: E402
from services import Services  # noqa: E402
from status import Battery, Jetson, dot  # noqa: E402
from testrun import Tests  # noqa: E402

CFG_PATH = Path(os.environ.get("TWIN_DASHBOARD_CONFIG", HERE / "twin_dashboard.yaml"))
CFG = yaml.safe_load(open(CFG_PATH))


def tk(p):
    p = Path(p)
    return p if p.is_absolute() else TOOLKIT / p


def log_root():
    if os.environ.get("TWIN_LOG_ROOT"):
        return Path(os.environ["TWIN_LOG_ROOT"])
    if (TOOLKIT.parent / "coord_core").is_dir():      # toolkit inside a CSCI-513 checkout
        return TOOLKIT.parent / "jetauto_recordings" / "twin_dashboard"
    return tk(CFG["logging"]["root"])


class App:
    def __init__(self, fake: bool):
        self.fake = fake
        self.stopping = False
        self.t_start = time.monotonic()
        self.lock = threading.RLock()
        self.clients = set()
        root = log_root()
        repos = {"toolkit": TOOLKIT}
        if (TOOLKIT.parent / ".git").exists():
            repos["csci513"] = TOOLKIT.parent
        self.book = Logbook(root, "session_fake" if fake else "session", CFG_PATH, repos,
                            CFG["logging"]["disk_warn_percent"])
        self.ev = self.book.event
        self.ev("dashboard", "info", f"started ({'fake robot' if fake else 'ROS 2'}), logs in {self.book.dir}")
        if fake:
            from sources import FakeSource
            self.src = FakeSource(CFG)
        else:
            from sources import RosSource
            self.src = RosSource(CFG)
        self.guard = DriveGuard(CFG["drive"])
        self.battery = Battery(CFG["battery"])
        self.jetson = Jetson(CFG["jetson"])
        self.twin, self.twin_error = None, None
        on_robot = Path.home().joinpath("ros2_ws/.robotrc").exists()
        if on_robot and not CFG["twin"].get("physics_on_robot", False):
            self.twin_error = "twin runs on the Mac/laptop, not the robot (twin.physics_on_robot in twin_dashboard.yaml)"
        elif CFG["twin"]["physics"]:
            try:
                from twin import Twin
                self.twin = Twin(CFG["twin"], TOOLKIT)
            except Exception as e:                       # the page still works without the twin
                self.twin_error = str(e)
                self.ev("twin", "error", f"MuJoCo twin not available: {e}")
        else:
            self.twin_error = "twin.physics is false in twin_dashboard.yaml"
        self.anchor = None                               # campus pose = anchor * robot map pose
        self.sending = False                             # last control tick sent a non-zero command
        self.snap = {}
        self.divergence = None
        self.checks = {}
        self.check_fails = {}                            # failures in a row per check (check_fail_count)
        self.prev = {}                                   # last value per watched item, for events
        env = ""
        if not fake and Path.home().joinpath("ros2_ws/.robotrc").exists():
            env = f"source {TOOLKIT}/scripts/env.sh >/dev/null 2>&1; "
        elif not fake and Path("/opt/ros/humble/setup.bash").exists():
            env = "source /opt/ros/humble/setup.bash; "
        self.env_prefix = env
        self.services = Services(CFG["services"], TOOLKIT, env, fake, self.book.dir, self.ev)
        self.tests = Tests(self, CFG["tests"], TOOLKIT)
        self.ioloop = None

    # ------------------------------------------------------------------ helpers
    def real_pose(self):
        p = self.snap.get("pose")
        return None if p is None else (p["x"], p["y"], p["yaw"])

    def real_in_twin(self):
        rp = self.real_pose()
        return None if rp is None or self.anchor is None else compose(self.anchor, rp)

    def set_anchor(self, twin_pose=None, why=""):
        rp = self.real_pose()
        if rp is None:
            self.ev("twin", "warn", "cannot anchor: no robot pose (TF map->base_footprint) yet")
            return False
        if twin_pose is None:
            twin_pose = self.twin.pose() if self.twin else (0.0, 0.0, 0.0)
        self.anchor = anchor_from(rp, twin_pose)
        self.ev("twin", "info", f"anchored the robot at campus ({twin_pose[0]:.2f}, {twin_pose[1]:.2f}, "
                f"{math.degrees(twin_pose[2]):.0f} deg){' ' + why if why else ''}")
        return True

    def watch(self, key, value, severity, why):
        """Log an event only when `value` changes."""
        if self.prev.get(key, object()) != value:
            self.prev[key] = value
            if why:
                self.ev(key.split(":")[0], severity, why)

    # ------------------------------------------------------------------ control loop (thread)
    def control_loop(self):
        dt = 1.0 / CFG["twin"]["physics_hz"]
        next_t = time.monotonic()
        while not self.stopping:
            next_t += dt
            try:
                self.control_tick(dt)
            except Exception as e:
                self.ev("control", "error", f"control tick failed: {e!r}")
                time.sleep(0.5)
            time.sleep(max(0.0, next_t - time.monotonic()))

    def control_tick(self, dt):
        t = time.monotonic()
        snap = self.src.snapshot()
        scan = self.src.scan_xy()
        with self.lock:
            self.snap = snap
            if self.tests.running:          # the test drives the twin and the robot
                if snap.get("battery_v") is not None:
                    self.battery.add(t, snap["battery_v"])
                self.sending = False
                return
            g = self.guard
            twin_cmd = g.command(t, scan)
            real_cmd = g.real_command(t, scan)
            if self.twin:
                if g.mode == "mirror":
                    rt = self.real_in_twin()
                    if rt is not None:
                        self.twin.set_pose(rt)
                else:
                    self.twin.drive(twin_cmd, dt)
            # what reaches the real robot
            if real_cmd is not None and any(abs(v) > 1e-6 for v in real_cmd):
                self.src.send_twist(*real_cmd)
                self.sending = True
                self.battery.motors_active(t)
            elif self.sending:
                for _ in range(3):
                    self.src.send_twist(0.0, 0.0, 0.0)
                self.sending = False
            seen = snap.get("cmd_seen")
            if seen and any(abs(seen[k]) > 1e-3 for k in ("vx", "vy", "wz")):
                self.battery.motors_active(t)
            if snap.get("battery_v") is not None:
                self.battery.add(t, snap["battery_v"])
            rt = self.real_in_twin()
            self.divergence = (distance(rt, self.twin.pose()) if self.twin and rt is not None
                               and g.mode == "drive" and g.armed else None)

    # ------------------------------------------------------------------ status (2 Hz, ioloop)
    def status(self):
        S = CFG["sensors"]
        with self.lock:
            g, snap = self.guard, self.snap
            sens = []
            for s in S["list"]:
                r = self.src.rate(s["name"])
                d = dot(r, s["hz"], S["ok_fraction"], S["stale_s"])
                svc = self.services.by.get(s.get("service", ""))
                if svc is not None and not svc.state().startswith("running") and d != "green":
                    d = "grey"                   # its service is off: not a fault (sensors.list service)
                sens.append({"name": s["name"], "topic": s["topic"], "hz": r["hz"], "age": r["age"],
                             "expected": s["hz"], "dot": d})
            r = self.src.rate("pose")
            sens.append({"name": "pose", "topic": f"TF {CFG['frames']['map']}->{CFG['frames']['base']}",
                         "hz": r["hz"], "age": r["age"], "expected": S["pose_hz"],
                         "dot": dot(r, S["pose_hz"], S["ok_fraction"], S["stale_s"])})
            for name, ok in self.checks.items():
                sens.append({"name": name, "topic": "check", "hz": None, "age": None, "expected": None,
                             "dot": "green" if ok else "red" if ok is False else "grey"})
            bat = self.battery.view()
            pubs = self.src.cmd_publishers()
            st = {
                "t": "status", "name": CFG["name"], "fake": self.fake, "battery": bat, "jetson": self.jetson.view(),
                "sensors": sens, "estop": g.estop or bool(snap.get("estop")), "mode": g.mode, "armed": g.armed,
                "drive_reason": g.reason, "domain": os.environ.get("ROS_DOMAIN_ID", "0"),
                "cmd_publishers": pubs, "anchored": self.anchor is not None,
                "divergence": None if self.divergence is None else round(self.divergence, 3),
                "twin_error": self.twin_error, "collisions": self.twin.collisions() if self.twin else [],
                "services": [s.view() for s in self.services.list], "disk": self.book.disk(),
                "log_dir": str(self.book.dir), "events": list(self.book.recent)[-40:],
                "limits": {k: CFG["drive"][k] for k in ("max_linear", "max_lateral", "max_angular", "slow_factor")},
                "tests": self.tests.view(),
            }
        # events on changes
        for s in sens:
            if s["topic"] == "check":            # shell checks log their own events (run_checks)
                continue
            up = time.monotonic() - self.t_start
            if up < CFG["sensors"]["startup_grace_s"] or (
                    s["age"] is None and up < CFG["sensors"].get("never_seen_grace_s", 0)):
                self.prev[f"sensor:{s['name']}"] = None      # still starting (relay_slam takes ~30-50 s)
                continue
            if s["dot"] == "grey":                           # its service is off on purpose
                self.prev[f"sensor:{s['name']}"] = "grey"
                continue
            word = {"green": "OK", "amber": "slow"}.get(s["dot"], "stale")
            age = "never received" if s["age"] is None else f"last {s['age']} s ago"
            self.watch(f"sensor:{s['name']}", s["dot"], "info" if s["dot"] == "green" else "warn",
                       f"{s['name']} {word} ({s['hz']} Hz, {age}) on {s['topic']}")
        self.watch("battery:level", bat["level"], "warn" if bat["level"] != "ok" else "info",
                   f"battery {bat['volts']} V: {bat['level']}" if bat["volts"] is not None else "")
        self.watch("drive:reason", st["drive_reason"], "warn", st["drive_reason"])
        self.watch("motors:publishers", tuple(pubs), "info", f"publishing to {CFG['topics']['cmd']}: {pubs or 'nobody'}")
        div_bad = self.divergence is not None and self.divergence > CFG["drive"]["divergence_warn_m"]
        self.watch("twin:divergence", div_bad, "warn" if div_bad else "info",
                   f"twin/real divergence {self.divergence:.2f} m" if div_bad else
                   ("twin/real divergence back under the limit" if "twin:divergence" in self.prev else ""))
        self.watch("disk:full", st["disk"]["warn"], "warn",
                   f"log disk {st['disk']['percent']}% full ({st['disk']['free_gb']} GB free)" if st["disk"]["warn"] else "")
        return st

    def csv_row(self):
        with self.lock:
            b, j = self.battery.view(), self.jetson.view()
            rp, tp = self.real_pose(), self.twin.pose() if self.twin else None
            seen = self.snap.get("cmd_seen") or {}
            return {"battery_v": b["volts"], "battery_pct": b["percent"], "minutes_left": b["minutes_left"],
                    "cpu_pct": j.get("cpu_pct"), "gpu_pct": j.get("gpu_pct"), "ram_used_mb": j.get("ram_used_mb"),
                    "temp_c": j.get("temp_c"), "wifi_dbm": j.get("wifi_dbm"), "mode": self.guard.mode,
                    "armed": self.guard.armed, "estop": self.guard.estop,
                    "pose_x": rp and rp[0], "pose_y": rp and rp[1], "pose_yaw": rp and rp[2],
                    "twin_x": tp and tp[0], "twin_y": tp and tp[1], "twin_yaw": tp and tp[2],
                    "cmd_vx": seen.get("vx"), "cmd_vy": seen.get("vy"), "cmd_wz": seen.get("wz"),
                    "divergence_m": self.divergence,
                    "pose_age_s": (self.snap.get("pose") or {}).get("age"),
                    "slam_age_s": (self.snap.get("pose") or {}).get("slam_age")}

    def poses_msg(self):
        with self.lock:
            m = {"t": "pose", "mode": self.guard.mode}
            if self.twin:
                m["bodies"] = self.twin.poses()
                m["twin"] = [round(x, 4) for x in self.twin.pose()]
            rt = self.real_in_twin()
            if rt is None and self.twin is None:         # no twin (robot): draw the SLAM pose as is
                rt = self.real_pose()
            m["real"] = None if rt is None else [round(x, 4) for x in rt]
            seen = self.snap.get("cmd_seen")
            m["cmd"] = None if not seen else [round(seen[k], 3) for k in ("vx", "vy", "wz")]
            m["imu"] = self.snap.get("imu")
            if self.tests.running and self.tests.live:
                m["test"] = self.tests.live
            return m

    def scan_msg(self):
        pts = self.src.scan_xy()
        n = CFG["server"]["scan_max_points"]
        if len(pts) > n:
            step = len(pts) / n
            pts = [pts[int(i * step)] for i in range(n)]
        with self.lock:
            rt = self.real_in_twin()
            at = rt if rt is not None else (self.twin.pose() if self.twin else (0.0, 0.0, 0.0))
        return {"t": "scan", "at": [round(x, 4) for x in at], "xy": [round(v, 3) for p in pts for v in p]}

    def run_checks(self):
        while not self.stopping:
            for c in CFG["sensors"]["checks"]:
                if self.fake and c.get("robot_only"):
                    self.checks[c["name"]] = None
                    continue
                try:
                    ok = subprocess.run(["bash", "-c", f"cd {TOOLKIT} && {c['cmd']}"], capture_output=True,
                                        timeout=20).returncode == 0
                except subprocess.TimeoutExpired:
                    ok = False
                fails = 0 if ok else self.check_fails.get(c["name"], 0) + 1
                self.check_fails[c["name"]] = fails
                if not ok and fails < CFG["sensors"].get("check_fail_count", 1):
                    continue                     # one slow query under load is not a failure yet
                if self.checks.get(c["name"]) != ok:
                    self.ev("check", "info" if ok else "warn", f"{c['name']} check {'OK' if ok else 'failed'}: {c['cmd']}")
                self.checks[c["name"]] = ok
            try:
                self.services.refresh_external(self.src.node_names())
            except Exception:
                pass
            for _ in range(int(CFG["sensors"]["check_period_s"] * 10)):
                if self.stopping:
                    return
                time.sleep(0.1)

    # ------------------------------------------------------------------ page actions
    def action(self, m):
        a = m.get("t")
        t = time.monotonic()
        with self.lock:
            g = self.guard
            if a == "keys":
                if self.tests.running:
                    return None
                g.request(t, m.get("vx", 0), m.get("vy", 0), m.get("wz", 0), bool(m.get("slow")))
            elif a == "estop":
                g.trigger_estop()
                self.src.send_estop(True)
                for _ in range(3):
                    self.src.send_twist(0.0, 0.0, 0.0)
                self.sending = False
                self.ev("safety", "warn", "E-STOP pressed on the page: zero velocity, /estop and /car0/estop latched")
            elif a == "estop_reset":
                g.reset_estop()
                self.src.send_estop(False)
                self.ev("safety", "info", "E-STOP released on the page (hw_adapter's /car0/estop stays latched until restart)")
            elif a == "mode":
                old = g.mode
                g.set_mode(m.get("mode", "sim"))
                if g.mode != old:
                    if self.sending:
                        self.src.send_twist(0.0, 0.0, 0.0)
                        self.sending = False
                    if g.mode in ("mirror", "drive") and self.anchor is None:
                        self.set_anchor(why="(automatic: where the twin is now)")
                    self.ev("drive", "info", f"mode {old} -> {g.mode}")
            elif a == "arm":
                want = bool(m.get("on"))
                pubs = [p for p in self.src.cmd_publishers() if not p.endswith("twin_dashboard")]
                if want and pubs:
                    self.ev("drive", "warn", f"not armed: {pubs} already publish {CFG['topics']['cmd']}")
                elif want and g.mode == "drive" and self.anchor is None and not self.set_anchor(why="(on arm)"):
                    self.ev("drive", "warn", "not armed: no robot pose to anchor the twin to")
                else:
                    on = g.arm(want)
                    if not on:
                        self.src.send_twist(0.0, 0.0, 0.0)
                        self.sending = False
                    self.ev("drive", "warn" if on else "info",
                            "ARMED: keyboard drives the real robot" if on else
                            ("disarmed" if not want else "not armed: Drive mode and no E-STOP needed"))
            elif a == "anchor":
                self.set_anchor((float(m["x"]), float(m["y"]), float(m["yaw"])), "(placed on the map)")
                if self.twin and g.mode != "mirror":
                    self.twin.set_pose((float(m["x"]), float(m["y"]), float(m["yaw"])))
            elif a == "place_twin" and self.twin:
                self.twin.set_pose((float(m["x"]), float(m["y"]), float(m["yaw"])))
            elif a == "home" and self.twin:
                self.twin.set_pose(tuple(self.twin.home))
            elif a == "svc":
                s = self.services.by.get(m.get("name"))
                if s:
                    threading.Thread(target=s.start if m.get("do") == "start" else s.stop, daemon=True).start()
            elif a == "svc_log":
                s = self.services.by.get(m.get("name"))
                return {"t": "svc_log", "name": m.get("name"), "log": s.view(200)["log"] if s else []}
            elif a == "test_check":
                threading.Thread(target=self.tests.check, args=(m["scenario"], m.get("variant", "full"),
                                 m.get("source", "twin"), m.get("place")), daemon=True).start()
            elif a == "test_find":
                threading.Thread(target=self.tests.find_space, args=(m["scenario"], m.get("variant", "full")),
                                 daemon=True).start()
            elif a == "test_rotate":
                threading.Thread(target=self.tests.rotate, args=(float(m.get("deg", 0)),), daemon=True).start()
            elif a == "test_start":
                self.tests.start(m.get("scenario"), m.get("variant", "full"), m.get("source"))
            elif a == "test_stop":
                self.tests.stop()
            elif a == "test_result":
                return {"t": "test_result", "result": self.tests.result}
            elif a == "ping":
                return {"t": "pong", "id": m.get("id")}
        return None

    def push_result(self, res):
        if self.ioloop:
            self.ioloop.add_callback(broadcast, {"t": "test_result", "result": res})

    def disconnected(self):
        with self.lock:
            if not self.clients and self.guard.armed:
                self.guard.arm(False)
                self.src.send_twist(0.0, 0.0, 0.0)
                self.sending = False
                self.ev("safety", "warn", "last page closed while armed: disarmed and sent zero velocity")

    def shutdown(self):
        self.stopping = True
        self.tests.stop("dashboard stopping")
        self.ev("dashboard", "info", "stopping: zero velocity, services, logs")
        try:
            for _ in range(3):
                self.src.send_twist(0.0, 0.0, 0.0)
        except Exception:
            pass
        if CFG["stop_services_on_exit"]:
            self.services.stop_all()
        self.jetson.close()
        self.src.close()
        self.book.close()


class ViewerApp:
    """--view ROBOT: the robot's live dashboard drawn on this machine's MuJoCo USC campus (read-only).

    The robot (no MuJoCo, 4 GB) runs the tests; this connects to its page socket, moves the local twin's
    JetAuto to the real robot's campus pose and passes everything on to the pages opened here
    (?projector for the floor projector). Buttons on these pages do nothing: drive and start tests on
    the robot's own page."""

    def __init__(self, robot: str):
        self.robot = robot if ":" in robot else f"{robot}:{CFG['server']['port']}"
        self.clients = set()
        self.lock = threading.RLock()
        self.last_status = None
        self.twin, self.twin_error = None, None
        try:
            from twin import Twin
            self.twin = Twin(CFG["twin"], TOOLKIT)
        except Exception as e:
            self.twin_error = str(e)
            print(f"no MuJoCo campus here: {e}", flush=True)

    def status(self):
        return self.last_status

    def action(self, m):
        return {"t": "pong", "id": m.get("id")} if m.get("t") == "ping" else None

    def disconnected(self):
        pass

    def relay(self, raw):
        d = json.loads(raw)
        if d.get("t") == "status":
            d["twin_error"], d["viewer"] = self.twin_error, self.robot
            self.last_status = d
        elif d.get("t") == "pose" and self.twin is not None and d.get("real"):
            with self.lock:                          # the campus JetAuto follows the real robot
                self.twin.set_pose(tuple(d["real"]))
                d["bodies"], d["twin"] = self.twin.poses(), d["real"]
        broadcast(d)

    async def run(self):
        url = f"ws://{self.robot}/ws"
        while True:
            try:
                conn = await tornado.websocket.websocket_connect(url, max_message_size=64 << 20)
                print(f"connected to the robot: {url}", flush=True)
                while True:
                    raw = await conn.read_message()
                    if raw is None:
                        break
                    try:
                        self.relay(raw)
                    except Exception as e:
                        print(f"bad message from the robot: {e}", flush=True)
                print("robot connection closed, reconnecting...", flush=True)
            except Exception as e:
                print(f"cannot reach the robot at {url} ({e}); retrying in 2 s", flush=True)
            await tornado.gen.sleep(2.0)


APP: App = None


# ---------------------------------------------------------------------- web
class Static(tornado.web.StaticFileHandler):
    def set_extra_headers(self, path):
        self.set_header("Cache-Control", "no-cache")


class SceneFile(tornado.web.RequestHandler):
    blobs = {}

    def get(self, kind):
        if APP.twin is None:
            raise tornado.web.HTTPError(404, APP.twin_error or "no twin")
        if not self.blobs:
            jb, bb = APP.twin.scene_export(tk(CFG["twin"]["assets_dir"]) / ".cache")
            self.blobs.update(json=(jb, gzip.compress(jb, 6)), bin=(bb, gzip.compress(bb, 6)))
        raw, gz = self.blobs[kind]
        self.set_header("Content-Type", "application/json" if kind == "json" else "application/octet-stream")
        if "gzip" in self.request.headers.get("Accept-Encoding", ""):
            self.set_header("Content-Encoding", "gzip")
            self.write(gz)
        else:
            self.write(raw)


class Index(tornado.web.RequestHandler):
    def get(self):
        self.set_header("Cache-Control", "no-cache")
        self.write((HERE / "static" / "index.html").read_bytes())


class WS(tornado.websocket.WebSocketHandler):
    def check_origin(self, origin):
        return True

    def open(self):
        APP.clients.add(self)
        st = APP.status()
        if st:
            self.write_message(json.dumps(st, default=str))

    def on_message(self, raw):
        try:
            reply = APP.action(json.loads(raw))
        except Exception as e:
            APP.ev("page", "error", f"bad page message {raw[:80]!r}: {e}")
            return
        if reply:
            self.write_message(json.dumps(reply))

    def on_close(self):
        APP.clients.discard(self)
        APP.disconnected()


def broadcast(msg):
    if not APP.clients:
        return
    raw = json.dumps(msg, default=str, separators=(",", ":"))
    for c in list(APP.clients):
        try:
            c.write_message(raw)
        except tornado.websocket.WebSocketClosedError:
            APP.clients.discard(c)


def main():
    global APP
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fake", action="store_true", help="simulated robot, no ROS needed")
    ap.add_argument("--no-services", action="store_true", help="do not autostart services")
    ap.add_argument("--view", metavar="ROBOT_IP", help="show that robot's dashboard on the local MuJoCo campus")
    a = ap.parse_args()
    if a.view:
        return view_main(a.view)
    APP = App(a.fake)
    APP.src.start()
    if not a.no_services:
        def autostart():
            # give ROS discovery a moment, so software that already runs is not started twice
            time.sleep(0 if a.fake else 3.0)
            try:
                APP.services.refresh_external(APP.src.node_names())
            except Exception:
                pass
            APP.services.autostart()
        threading.Thread(target=autostart, daemon=True).start()
    threading.Thread(target=APP.control_loop, daemon=True).start()
    threading.Thread(target=APP.run_checks, daemon=True).start()

    vendor = HERE.parent / "dashboard" / "static" / "vendor"
    app = tornado.web.Application([
        (r"/", Index),
        (r"/ws", WS),
        (r"/scene\.(json|bin)", SceneFile),
        (r"/static/(.*)", Static, {"path": str(HERE / "static")}),
        (r"/vendor/(.*)", Static, {"path": str(vendor)}),
    ], compress_response=True)
    port = CFG["server"]["port"]
    app.listen(port)
    S = CFG["server"]
    tornado.ioloop.PeriodicCallback(lambda: broadcast(APP.status()), 1000 / S["status_hz"]).start()
    tornado.ioloop.PeriodicCallback(lambda: broadcast(APP.poses_msg()), 1000 / S["pose_hz"]).start()
    tornado.ioloop.PeriodicCallback(lambda: broadcast(APP.scan_msg()), 1000 / S["scan_hz"]).start()
    tornado.ioloop.PeriodicCallback(lambda: APP.book.sensors(APP.csv_row()),
                                    1000 / CFG["logging"]["sensors_csv_hz"]).start()
    print(f"Mission Control on port {port}: open http://localhost:{port}", flush=True)

    loop = tornado.ioloop.IOLoop.current()
    APP.ioloop = loop

    def bye(*_):
        loop.asyncio_loop.call_soon_threadsafe(loop.stop)
    signal.signal(signal.SIGINT, bye)
    signal.signal(signal.SIGTERM, bye)
    try:
        loop.start()
    finally:
        APP.shutdown()
        # everything is stopped and logged; exit now so the rclpy spin threads are not torn down
        # by the interpreter (that aborted with "terminate called without an active exception")
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)


def view_main(robot):
    global APP
    APP = ViewerApp(robot)
    vendor = HERE.parent / "dashboard" / "static" / "vendor"
    app = tornado.web.Application([
        (r"/", Index),
        (r"/ws", WS),
        (r"/scene\.(json|bin)", SceneFile),
        (r"/static/(.*)", Static, {"path": str(HERE / "static")}),
        (r"/vendor/(.*)", Static, {"path": str(vendor)}),
    ], compress_response=True)
    port = CFG["server"]["port"]
    app.listen(port)
    loop = tornado.ioloop.IOLoop.current()
    loop.add_callback(APP.run)
    print(f"Viewer for the robot at {APP.robot} on port {port}:", flush=True)
    print(f"  projector (campus map only, full screen): http://localhost:{port}/?projector", flush=True)
    print(f"  full page (read-only):                   http://localhost:{port}/", flush=True)
    signal.signal(signal.SIGINT, lambda *_: loop.asyncio_loop.call_soon_threadsafe(loop.stop))
    signal.signal(signal.SIGTERM, lambda *_: loop.asyncio_loop.call_soon_threadsafe(loop.stop))
    loop.start()
    os._exit(0)


if __name__ == "__main__":
    main()
