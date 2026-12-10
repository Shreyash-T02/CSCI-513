#!/usr/bin/env python3
"""CSCI-513 coordination dashboard: run and watch the CBF + lease-lock scheduler tests,
the four scenarios with ghost cars, and real-robot HIL runs, from a browser.

    ~/share/tmp/jetauto_toolkit/scripts/coord_dashboard.sh     then open http://<robot ip>:8091

Every test is a plain shell command (shown on the page and printed here) run as its own
process group, so Stop and E-STOP always reach it. Settings: coord_dashboard.yaml.
Results (log.txt + result.json per test) go to paths.results.

Safety:
- fake-robot runs use network.fake_domain_id, a separate ROS domain: nothing they publish can
  reach the real motor driver or SLAM.
- real-robot runs are never part of "Run all"; they need an explicit start and a SLAM pose.
- E-STOP publishes /car0/estop=true (hw_adapter latches zero velocity) and zero Twist on
  /controller/cmd_vel in the robot's domain, then stops every running test.
"""
import asyncio
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import tornado.ioloop
import tornado.web
import tornado.websocket
import yaml

HERE = Path(__file__).resolve().parent
TOOLKIT = HERE.parents[1]
CFG = yaml.safe_load(open(HERE / "coord_dashboard.yaml"))


def tk(p):
    p = Path(p)
    return p if p.is_absolute() else TOOLKIT / p


REPO = Path(os.environ["COORD_REPO"]) if os.environ.get("COORD_REPO") else tk(CFG["paths"]["repo"])
WS = tk(CFG["paths"]["workspace"])
RESULTS = Path(os.environ["COORD_RESULTS"]) if os.environ.get("COORD_RESULTS") else tk(CFG["paths"]["results"])
ROBOT_SCEN = tk(CFG["paths"]["robot_scenarios"])
TRACE = REPO / CFG["paths"]["wifi_trace"]
NET, ROBOT, TESTS = CFG["network"], CFG["robot"], CFG["tests"]
sys.path.insert(0, str(REPO))
from fastsim.scenarios import load_scenario  # noqa: E402

ENV_PREFIX = (f"if [ -f $HOME/ros2_ws/.robotrc ]; then source {TOOLKIT}/scripts/env.sh >/dev/null 2>&1; "
              f"elif [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi; "
              f"[ -f {WS}/install/setup.bash ] && source {WS}/install/setup.bash; "
              f"export PYTHONPATH={REPO}:$PYTHONPATH; cd {REPO}; ")
ANSI = re.compile(r"\x1b\[[0-9;]*m")
COLORS = None

# ------------------------------------------------------------------ ROS side (optional)
try:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Bool
    from tf2_msgs.msg import TFMessage
    HAVE_ROS = True
except Exception as e:      # dashboard still runs offline tests without ROS
    HAVE_ROS, ROS_ERR = False, str(e)
try:
    from coord_msgs.msg import AgentDiag
    HAVE_MSGS = True
except Exception:
    HAVE_MSGS = False


class Monitor:
    """One rclpy context on one ROS domain: watches car odom/diag, TF and can E-STOP."""

    def __init__(self, domain, car_ids=(), name="coord_dashboard"):
        self.domain, self.cars, self.lock = domain, {}, threading.Lock()
        self.tf_seen, self.trace, self.t0 = {}, {}, time.time()
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=int(domain))
        self.node = rclpy.create_node(name, context=self.ctx)
        n = self.node
        for k in car_ids:
            n.create_subscription(Odometry, f"/car{k}/odom", lambda m, k=k: self.on_odom(k, m),
                                  qos_profile_sensor_data)
            if HAVE_MSGS:
                n.create_subscription(AgentDiag, f"/car{k}/diag", lambda m, k=k: self.on_diag(k, m), 10)
        n.create_subscription(TFMessage, "/tf", self.on_tf, 50)
        self.pub_estop = n.create_publisher(Bool, "/car0/estop", 1)
        self.pub_twist = n.create_publisher(Twist, "/controller/cmd_vel", 1)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(n)
        self.alive = True
        threading.Thread(target=self.spin, daemon=True).start()

    def spin(self):
        while self.alive and self.ctx.ok():
            try:
                self.ex.spin_once(timeout_sec=0.1)
            except Exception:
                time.sleep(0.1)

    def car(self, k):
        return self.cars.setdefault(k, {"id": k})

    def on_odom(self, k, m):
        q = m.pose.pose.orientation
        with self.lock:
            c = self.car(k)
            c.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y, v=m.twist.twist.linear.x,
                     yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                     seen=time.time())

    def on_diag(self, k, m):
        with self.lock:
            self.car(k).update(lock=m.lock_state, cbf=m.cbf_status, fail_safe=m.fail_safe,
                               min_h=None if math.isinf(m.min_h_belief) else m.min_h_belief,
                               accel=m.accel, s=m.s)

    def on_tf(self, m):
        now = time.time()
        for t in m.transforms:
            self.tf_seen[(t.header.frame_id.lstrip("/"), t.child_frame_id.lstrip("/"))] = now

    def tf_recent(self, parent, child, age=3.0):
        return time.time() - self.tf_seen.get((parent, child), 0) < age

    def snapshot(self):
        with self.lock:
            return {k: dict(c) for k, c in self.cars.items()}

    def sample(self):
        """Record a 5 Hz trace for the replay viewer after the run."""
        t = round(time.time() - self.t0, 2)
        for k, c in self.snapshot().items():
            if "x" not in c:
                continue
            tr = self.trace.setdefault(k, {f: [] for f in ("t", "x", "y", "v", "lock_state", "cbf",
                                                            "min_h_belief", "active", "fail_safe")})
            for f, v in (("t", t), ("x", c["x"]), ("y", c["y"]), ("v", c.get("v")),
                         ("lock_state", c.get("lock")), ("cbf", c.get("cbf")),
                         ("min_h_belief", c.get("min_h")), ("active", True),
                         ("fail_safe", c.get("fail_safe"))):
                tr[f].append(v)

    def subscribers(self, topic):
        try:
            return self.node.count_subscribers(topic)
        except Exception:
            return 0

    def publishers(self, topic):
        try:
            return self.node.count_publishers(topic)
        except Exception:
            return 0

    def estop(self):
        for _ in range(5):
            self.pub_estop.publish(Bool(data=True))
            self.pub_twist.publish(Twist())
            time.sleep(0.02)

    def close(self):
        self.alive = False
        try:
            self.ex.shutdown(timeout_sec=1.0)
            self.node.destroy_node()
            rclpy.shutdown(context=self.ctx)
        except Exception:
            pass


PROBE = None   # Monitor on the real robot's domain (TF / motor driver / e-stop)


# ------------------------------------------------------------------ scenarios and fit
def scen_file(name):
    f = ROBOT_SCEN / f"{name}.yaml"
    return str(f) if f.exists() else name


def scen_info(name):
    sc = load_scenario(scen_file(name))
    c0 = next(c for c in sc.cars if c.id == 0)
    p = sc.paths[c0.path]
    x0, y0 = p.pos(c0.s0)
    yaw = p.heading(c0.s0)
    # robot path in the robot's own start frame (+x = straight ahead, +y = left)
    rel = []
    for (x, y) in [p.pos(s) for s in [c0.s0 + i * 0.05 for i in range(int((p.length - c0.s0) / 0.05) + 1)]]:
        dx, dy = x - x0, y - y0
        rel.append((dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)))
    ahead = max(r[0] for r in rel)
    left, right = max(r[1] for r in rel), min(r[1] for r in rel)
    width = left - right + 2 * 0.2 + 0.2          # path span + footprint + 0.1 m each side
    n = len(sc.cars)
    robot_sized = (ROBOT_SCEN / f"{name}.yaml").exists() or name == "hil_cross_2"
    fits_floor = ahead + 0.3 <= ROBOT["floor_length_m"] and width <= ROBOT["floor_width_m"]
    jetson = n <= ROBOT["jetson_max_cars"]
    if not fits_floor:
        verdict, level = f"robot would need {ahead + 0.3:.1f} m x {width:.1f} m of floor: test it offline here, drive {name}_robot", "warn"
    elif not robot_sized:
        verdict, level = "fits, but ghosts drive 0.5 m/s while the robot is capped", "warn"
    elif jetson:
        verdict, level = "runs on the robot alone (ghosts on the Jetson) or with the laptop", "ok"
    else:
        verdict, level = f"{n} cars: ghosts must run on the laptop (two-machine)", "warn"
    return {"name": name, "cars": n, "ghosts": n - 1, "ahead_m": round(ahead, 2),
            "left_m": round(left, 2), "right_m": round(-right, 2), "width_m": round(width, 2),
            "start": [round(x0, 3), round(y0, 3), round(yaw, 4)], "robot_sized": robot_sized,
            "fits_floor": fits_floor, "jetson_ok": jetson, "verdict": verdict, "level": level,
            "file": scen_file(name),
            "paths": {k: [list(map(float, xy)) for xy in pp.points] for k, pp in sc.paths.items()},
            "boxes": {k: list(b) for k, b in sc.boxes.items()},
            "car_paths": {c.id: c.path for c in sc.cars}}


# ------------------------------------------------------------------ compatibility checks
def sh(cmd, timeout=15):
    try:
        return subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=timeout).stdout.strip()
    except Exception:
        return ""


def compat():
    out = []

    def add(name, level, detail):
        out.append({"name": name, "level": level, "detail": detail})

    add("ROS 2 Humble", "ok" if Path("/opt/ros/humble").exists() else "fail",
        "/opt/ros/humble" if Path("/opt/ros/humble").exists() else "not installed")
    if REPO.exists():
        head = sh(f"git -C {REPO} log -1 --format='%h %ad %s' --date=short")
        behind = sh(f"git -C {REPO} rev-list --count HEAD..{CFG['paths']['repo_branch']}") or "?"
        add("Team repo checkout", "ok" if behind in ("0", "?") else "warn",
            f"{REPO.name}: {head}" + ("" if behind in ("0", "?") else f"  ({behind} new commits: press Update code)"))
    else:
        add("Team repo checkout", "fail", f"{REPO} missing")
    mods = []
    for m in ("numpy", "yaml", "pandas", "matplotlib", "pytest", "pyarrow"):
        try:
            __import__(m)
        except Exception:
            mods.append(m)
    add("Python packages", "ok" if not mods else ("warn" if mods == ["pyarrow"] else "fail"),
        "numpy pandas matplotlib pyyaml pytest present" + (
            f"; missing: {', '.join(mods)}" + (" (only the big parameter sweeps need it)" if mods == ["pyarrow"] else "")
            if mods else ""))
    built = (WS / "install" / "coord_msgs").exists() and (WS / "install" / "coord_ros").exists()
    add("coord_msgs + coord_ros built", "ok" if built else "fail",
        f"{WS}/install" if built else "press Build ROS packages")
    add("ROS in the dashboard", "ok" if HAVE_ROS and HAVE_MSGS else "warn",
        "live map, lock states and E-STOP available" if HAVE_ROS and HAVE_MSGS else
        "rclpy/coord_msgs not importable: restart the dashboard after building")
    add("Fake runs isolated", "ok" if NET["fake_domain_id"] != NET["robot_domain_id"] else "fail",
        f"fake robot on ROS_DOMAIN_ID {NET['fake_domain_id']}, real robot on {NET['robot_domain_id']}")
    if PROBE:
        subs = PROBE.subscribers("/controller/cmd_vel")
        add("Robot base (motor driver)", "ok" if subs else "warn",
            f"{subs} subscriber(s) on /controller/cmd_vel" if subs else
            "nothing listens on /controller/cmd_vel: real-robot runs need ./relay_slam.sh (fake runs are fine)")
        slam = PROBE.tf_recent("map", "odom") and PROBE.tf_recent("odom", "base_footprint")
        add("SLAM pose (TF map->base_footprint)", "ok" if slam else "warn",
            "live" if slam else "not seen: start ./relay_slam.sh before a real-robot run")
        ghosts = [k for k in range(1, 8) if PROBE.publishers(f"/car{k}/odom")]
        add("Laptop ghosts on the network", "ok" if ghosts else "info",
            f"/car{ghosts} published (two-machine run possible)" if ghosts else
            "no ghost topics seen from a laptop (only needed for two-machine runs)")
    chrony = sh("chronyc tracking 2>/dev/null | grep -E 'System time|Leap'")
    m = re.search(r"System time\s*:\s*([0-9.]+) seconds", chrony)
    if m:
        off = float(m.group(1)) * 1000
        add("Clock sync (chrony)", "ok" if off < 10 else "warn", f"offset {off:.1f} ms")
    else:
        add("Clock sync (chrony)", "info", "chronyc not reachable from the container (needed for two-machine runs only)")
    mem = sh("free -m | awk '/Mem:/{print $7}'")
    load = os.getloadavg()[0]
    add("Jetson load", "ok" if load < 3 and int(mem or 0) > 500 else "warn",
        f"load {load:.1f}, {mem} MB free; up to {ROBOT['jetson_max_cars']} cars run on the Jetson alone")
    return out


# ------------------------------------------------------------------ jobs
JOBS, ORDER = {}, []
RUN_ALL = {"active": False, "task": None}
LIVE = {"job": None, "mon": None, "scen": None}


def new_job(jid, group, title, what, cmd=None, kind="shell", **extra):
    j = {"id": jid, "group": group, "title": title, "what": what, "cmd": cmd, "kind": kind,
         "status": "idle", "started": None, "ended": None, "log": deque(maxlen=4000),
         "summary": "", "result": None, "proc": None, "outdir": None, "in_all": True, **extra}
    JOBS[jid] = j
    ORDER.append(jid)
    return j


def define_jobs():
    trace = f"trace:{TRACE}"
    new_job("setup:update", "Setup", "Update code (git pull)",
            f"Fetches the team repo and fast-forwards {REPO.name} to {CFG['paths']['repo_branch']}.",
            f"git -C {REPO} fetch --all --prune && git -C {REPO} merge --ff-only {CFG['paths']['repo_branch']} "
            f"&& git -C {REPO} log -3 --format='%h %ad %an %s' --date=short", in_all=False)
    new_job("setup:build", "Setup", "Build ROS packages",
            "colcon build of coord_msgs and coord_ros from the repo (about 2 min on the Jetson).",
            f"colcon --log-base {WS}/log build --base-paths {REPO}/ros2_ws/src "
            f"--build-base {WS}/build --install-base {WS}/install", in_all=False)
    new_job("setup:compat", "Setup", "Compatibility check",
            "What this robot can run right now: ROS, build, motor driver, SLAM, clocks, load.", kind="compat")
    if TESTS.get("unit_tests", True):
        ign = "" if _has("pyarrow") else " --ignore=tests/test_sweep.py"
        new_job("unit", "Unit tests", "Repo test suite",
                "pytest: lock protocol, CBF stub, margins, channel, fastsim, ROS bridge logic (not the slow ones).",
                f"python3 -m pytest -q -m 'not slow' -p no:cacheprovider{ign}")
    for s in TESTS["scenarios"]:
        new_job(f"cbf:{s}", "CBF + scheduler (simulation size)", s,
                "fastsim, measured Wi-Fi delays, 4 variants. PASS = full stack: no collision, no deadlock, mutual exclusion.",
                f"python3 {HERE}/sim_job.py --repo {REPO} --scenario {scen_file(s)} --delay {trace} "
                f"--seed {NET['seed']} --out {{out}}", kind="sim", scen=s)
    for s in TESTS["robot_scenarios"]:
        new_job(f"cbf:{s}", "CBF + scheduler (robot size)", s,
                f"Same test on the robot-sized copy, every car capped at {ROBOT['sim_v_max']} m/s like the real robot.",
                f"python3 {HERE}/sim_job.py --repo {REPO} --scenario {scen_file(s)} --delay {trace} "
                f"--seed {NET['seed']} --param vehicle.v_max={ROBOT['sim_v_max']} --out {{out}}", kind="sim", scen=s)
    for s in ["hil_cross_2"] + TESTS["robot_scenarios"]:
        info = scen_info(s)
        x, y, yaw = info["start"]
        heavy = not info["jetson_ok"]
        new_job(f"ros:{s}", "ROS 2 + ghost cars, fake robot (nothing moves)", s,
                ("The full ROS chain on the Jetson: hw_adapter + one coord_agent per car + sim_env ghosts + "
                 "netem_relay, with fake_robot standing in for the JetAuto on its own ROS domain.")
                + (f" {info['cars']} cars overload the Jetson alone: expect stalls; run it two-machine." if heavy else ""),
                f"ROS_DOMAIN_ID={NET['fake_domain_id']} ros2 launch {HERE}/launch/hil_dry_run_light.launch.py fake:=true sim_time:=true "
                f"scenario:={info['file']} map_x:={x} map_y:={y} map_yaw:={yaw} v_cap:={ROBOT['v_cap']} "
                f"timeout_s:={TESTS['run_all_timeout_s'] - 20}",
                kind="ros", scen=s, domain=NET["fake_domain_id"],
                in_all=TESTS.get("ros_fake_runs", True) and not heavy)


def _has(m):
    try:
        __import__(m)
        return True
    except Exception:
        return False


def robot_cmds(scen, mode, variant, v_cap):
    info = scen_info(scen)
    x, y, yaw = info["start"]
    d = NET["robot_domain_id"]
    if mode == "one":
        robot = (f"ROS_DOMAIN_ID={d} ros2 launch {HERE}/launch/hil_dry_run_light.launch.py scenario:={info['file']} "
                 f"variant:={variant} map_x:={x} map_y:={y} map_yaw:={yaw} v_cap:={v_cap} "
                 f"timeout_s:={TESTS['run_all_timeout_s'] - 20}")
        return info, robot, None
    robot = (f"ROS_DOMAIN_ID={d} ros2 launch coord_ros hil.launch.py scenario:={info['file']} variant:={variant} "
             f"map_x:={x} map_y:={y} map_yaw:={yaw} v_cap:={v_cap}")
    fname = Path(info["file"]).name if info["file"].endswith(".yaml") else info["file"]
    laptop = ""
    if info["file"].endswith(".yaml"):
        laptop += f"scp ubuntu@<robot-ip>:{info['file']} ~/   # once, to get the scenario file\n"
        fname = f"~/{fname}"
    laptop += (f"export ROS_DOMAIN_ID={d}\n"
               f"ros2 launch coord_ros hil_ghosts.launch.py scenario:={fname} variant:={variant}")
    return info, robot, laptop


def job_view(j, log_lines=0):
    v = {k: j[k] for k in ("id", "group", "title", "what", "cmd", "kind", "status", "started", "ended",
                           "summary", "in_all")}
    v["has_result"] = j["result"] is not None
    v["scen"] = j.get("scen")
    if log_lines:
        v["log"] = list(j["log"])[-log_lines:]
    return v


def log(j, line):
    line = ANSI.sub("", line.rstrip("\n"))
    j["log"].append(line)


async def run_job(jid, cmd_override=None, real=False):
    j = JOBS[jid]
    if j["status"] == "running":
        return
    j.update(status="running", started=time.time(), ended=None, summary="", result=None)
    j["log"].clear()
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out = RESULTS / f"{stamp}_{jid.replace(':', '_')}"
    out.mkdir(parents=True, exist_ok=True)
    j["outdir"] = str(out)
    if j["kind"] == "compat":
        res = await asyncio.get_event_loop().run_in_executor(None, compat)
        fits = [scen_info(s) for s in TESTS["scenarios"] + TESTS["robot_scenarios"]]
        j["result"] = {"kind": "compat", "checks": res, "fit": fits}
        for c in res:
            log(j, f"[{c['level'].upper():4s}] {c['name']}: {c['detail']}")
        bad = [c for c in res if c["level"] == "fail"]
        j["status"] = "fail" if bad else "pass"
        j["summary"] = f"{sum(c['level'] == 'ok' for c in res)}/{len(res)} ok" + (f", {len(bad)} failing" if bad else "")
        j["ended"] = time.time()
        (out / "result.json").write_text(json.dumps(j["result"]))
        return
    cmd = (cmd_override or j["cmd"]).replace("{out}", str(out))
    j["cmd_run"] = cmd
    print(f"\n+ {cmd}", flush=True)
    log(j, f"+ {cmd}")
    mon = None
    if j["kind"] in ("ros", "robot") and HAVE_ROS:
        info = scen_info(j["scen"])
        dom = j.get("domain", NET["robot_domain_id"])
        mon = Monitor(dom, [int(k) for k in info["car_paths"]], name=f"coord_dash_{int(time.time())}")
        mon.t0 = time.time()
        LIVE.update(job=jid, mon=mon, scen=info)
    proc = await asyncio.create_subprocess_exec(
        "bash", "-c", ENV_PREFIX + cmd, stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.STDOUT, start_new_session=True)
    j["proc"] = proc
    sim_done = None
    sampler = None
    if mon:
        async def sample():
            while True:
                mon.sample()
                await asyncio.sleep(0.2)
        sampler = asyncio.ensure_future(sample())
    with open(out / "log.txt", "w") as f:
        f.write(f"+ {cmd}\n")
        while True:
            line = await proc.stdout.readline()
            if not line:
                break
            s = line.decode(errors="replace")
            f.write(ANSI.sub("", s))
            log(j, s)
            if "SIM_DONE " in s:
                try:
                    sim_done = json.loads(ANSI.sub("", s).split("SIM_DONE ", 1)[1].strip())
                except Exception:
                    pass
    rc = await proc.wait()
    j["proc"] = None
    if sampler:
        sampler.cancel()
    stopped = j.get("stopping")
    j["stopping"] = False
    if j["kind"] == "sim":
        try:
            j["result"] = json.loads((out / "result.json").read_text())
            fm = j["result"]["variants"]["full"]["metrics"]
            j["summary"] = (f"full: {fm['collisions']} collisions, deadlock {fm['deadlock']}, "
                            f"min_h {fm['min_h']:.2f}, clear {fm['time_to_clear'] or 0:.0f}s")
        except Exception:
            pass
        ok = rc == 0
    elif j["kind"] in ("ros", "robot"):
        info = LIVE["scen"] if LIVE["job"] == jid else scen_info(j["scen"])
        res = {"kind": "ros", "scenario": info["name"], "sim_done": sim_done,
               "paths": info["paths"], "boxes": info["boxes"],
               "cars": [{"id": int(k), "path": p} for k, p in info["car_paths"].items()],
               "radius": 0.2, "variants": {}}
        if mon:
            res["variants"]["live"] = {"metrics": sim_done or {}, "traj": mon.trace}
        j["result"] = res
        (out / "result.json").write_text(json.dumps(res))
        if sim_done:
            ok = (sim_done.get("all_finished") and not sim_done.get("collision")
                  and max((sim_done.get("max_cars_inside_region") or {"0": 0}).values()) <= 1)
            j["summary"] = (f"finished {sim_done.get('all_finished')}, min gap {sim_done.get('min_gap_m')} m, "
                            f"collision {sim_done.get('collision')}, max in box "
                            f"{max((sim_done.get('max_cars_inside_region') or {'0': 0}).values())}")
        else:
            ok = False
            j["summary"] = "no SIM_DONE (stopped or ghosts on the laptop)" if j["kind"] == "robot" else "no SIM_DONE"
        if mon:
            mon.close()
        if LIVE["job"] == jid:
            LIVE.update(mon=None)
    else:
        ok = rc == 0
        tail = [l for l in list(j["log"])[-5:] if l.strip()]
        j["summary"] = tail[-1][:140] if tail else f"exit {rc}"
    j["status"] = "stopped" if stopped else ("pass" if ok else "fail")
    j["ended"] = time.time()
    print(f"= {jid}: {j['status'].upper()}  {j['summary']}  ({out})", flush=True)


async def stop_job(jid):
    j = JOBS.get(jid)
    if not j or not j.get("proc"):
        return
    j["stopping"] = True
    pg = j["proc"].pid
    for sig, wait in ((signal.SIGINT, 6), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
        try:
            os.killpg(pg, sig)
        except ProcessLookupError:
            return
        for _ in range(wait * 10):
            if j.get("proc") is None:
                return
            await asyncio.sleep(0.1)


async def run_all():
    RUN_ALL["active"] = True
    try:
        for jid in list(ORDER):
            if not RUN_ALL["active"]:
                break
            j = JOBS[jid]
            if not j["in_all"] or j["kind"] == "robot":
                if j["status"] == "idle":
                    j["status"] = "skipped"
                continue
            if j["kind"] in ("ros",):
                task = asyncio.ensure_future(run_job(jid))
                try:
                    await asyncio.wait_for(asyncio.shield(task), TESTS["run_all_timeout_s"])
                except asyncio.TimeoutError:
                    await stop_job(jid)
                    await task
            else:
                await run_job(jid)
    finally:
        RUN_ALL["active"] = False


async def estop_all():
    print("\n!!! E-STOP: /car0/estop=true + zero /controller/cmd_vel, stopping every test", flush=True)
    RUN_ALL["active"] = False
    for m in {id(x): x for x in (PROBE, LIVE.get("mon")) if x}.values():
        m.estop()
    await asyncio.gather(*(stop_job(j) for j in JOBS if JOBS[j].get("proc")))
    if PROBE:
        PROBE.estop()


# ------------------------------------------------------------------ web
class Base(tornado.web.RequestHandler):
    def set_default_headers(self):
        self.set_header("Cache-Control", "no-store")

    def body(self):
        try:
            return json.loads(self.request.body or b"{}")
        except Exception:
            return {}


class Index(Base):
    def get(self):
        self.set_header("Content-Type", "text/html; charset=utf-8")
        self.write((HERE / "index.html").read_bytes())


class State(Base):
    def get(self):
        self.write({"jobs": [job_view(JOBS[j]) for j in ORDER], "run_all": RUN_ALL["active"]})


class Job(Base):
    def get(self, jid):
        j = JOBS.get(jid)
        if not j:
            raise tornado.web.HTTPError(404)
        v = job_view(j, 400)
        v["cmd_run"] = j.get("cmd_run")
        v["outdir"] = j["outdir"]
        v["result"] = j["result"]
        self.write(v)


class Action(Base):
    async def post(self, what):
        b = self.body()
        if what == "run":
            asyncio.ensure_future(run_job(b["id"]))
        elif what == "stop":
            RUN_ALL["active"] = False
            asyncio.ensure_future(stop_job(b["id"]))
        elif what == "run_all":
            if not RUN_ALL["active"]:
                for jid in ORDER:
                    if JOBS[jid]["status"] in ("skipped",):
                        JOBS[jid]["status"] = "idle"
                RUN_ALL["task"] = asyncio.ensure_future(run_all())
        elif what == "stop_all":
            RUN_ALL["active"] = False
            for jid in ORDER:
                asyncio.ensure_future(stop_job(jid))
        elif what == "estop":
            await estop_all()
        elif what == "robot_plan":
            info, robot, laptop = robot_cmds(b["scenario"], b["mode"], b.get("variant", "full"),
                                             float(b.get("v_cap", ROBOT["v_cap"])))
            problems = []
            if b["mode"] == "one" and not info["jetson_ok"]:
                problems.append(f"{info['cars']} cars is too many for the Jetson alone: choose Robot + laptop.")
            if not info["fits_floor"]:
                problems.append(info["verdict"])
            if PROBE and not (PROBE.tf_recent("map", "odom") and PROBE.tf_recent("odom", "base_footprint")):
                problems.append("No SLAM pose (TF map->base_footprint): run ./relay_slam.sh first.")
            if PROBE and not PROBE.subscribers("/controller/cmd_vel"):
                problems.append("No motor driver on /controller/cmd_vel: run ./relay_slam.sh first.")
            self.write({"info": info, "robot": robot, "laptop": laptop, "problems": problems})
            return
        elif what == "robot_start":
            info, robot, laptop = robot_cmds(b["scenario"], b["mode"], b.get("variant", "full"),
                                             float(b.get("v_cap", ROBOT["v_cap"])))
            jid = "robot:run"
            if jid not in JOBS:
                new_job(jid, "Real robot", "Real robot run", "", None, kind="robot", in_all=False)
            j = JOBS[jid]
            j.update(title=f"REAL ROBOT {b['scenario']} ({'robot+laptop' if b['mode'] == 'two' else 'robot only'})",
                     cmd=robot, scen=b["scenario"], domain=NET["robot_domain_id"],
                     what="The JetAuto drives. Keep a hand on the E-STOP.")
            asyncio.ensure_future(run_job(jid))
        self.write({"ok": True})


class Scen(Base):
    def get(self):
        names = TESTS["scenarios"] + TESTS["robot_scenarios"]
        self.write({"scenarios": [scen_info(n) for n in names], "floor": [ROBOT["floor_length_m"], ROBOT["floor_width_m"]],
                    "v_cap": ROBOT["v_cap"]})


class Live(tornado.websocket.WebSocketHandler):
    clients = set()

    def open(self):
        Live.clients.add(self)

    def on_close(self):
        Live.clients.discard(self)

    @classmethod
    def push(cls):
        if not cls.clients:
            return
        live = None
        if LIVE["job"] and LIVE["mon"]:
            j = JOBS[LIVE["job"]]
            live = {"job": LIVE["job"], "scen": LIVE["scen"]["name"], "cars": LIVE["mon"].snapshot(),
                    "t": round(time.time() - (j["started"] or time.time()), 1),
                    "paths": LIVE["scen"]["paths"], "boxes": LIVE["scen"]["boxes"]}
        running = [JOBS[j] for j in ORDER if JOBS[j]["status"] == "running"]
        msg = json.dumps({"jobs": [job_view(JOBS[j]) for j in ORDER], "run_all": RUN_ALL["active"],
                          "live": live, "running_log": list(running[0]["log"])[-14:] if running else [],
                          "running": running[0]["id"] if running else None})
        for c in list(cls.clients):
            try:
                c.write_message(msg)
            except Exception:
                cls.clients.discard(c)


def main():
    global PROBE
    RESULTS.mkdir(parents=True, exist_ok=True)
    if HAVE_ROS:
        try:
            PROBE = Monitor(NET["robot_domain_id"], [], name="coord_dashboard_probe")
        except Exception as e:
            print("ROS probe not started:", e)
    else:
        print("rclpy not importable, offline tests only:", ROS_ERR)
    define_jobs()
    app = tornado.web.Application([
        (r"/", Index), (r"/api/state", State), (r"/api/job/(.+)", Job),
        (r"/api/scenarios", Scen), (r"/api/(\w+)", Action), (r"/ws", Live)])
    port = CFG["server"]["port"]
    app.listen(port)
    tornado.ioloop.PeriodicCallback(Live.push, 250).start()
    print(f"coord dashboard on port {port}; results in {RESULTS}", flush=True)

    loop = asyncio.get_event_loop()

    def bye(*_):
        print("\nshutting down: stopping every test", flush=True)
        for jid in ORDER:
            p = JOBS[jid].get("proc")
            if p:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                except Exception:
                    pass
        if PROBE and any(JOBS[j]["kind"] == "robot" and JOBS[j]["status"] == "running" for j in ORDER):
            PROBE.estop()                       # a real robot run was active: leave it stopped

        def finish():
            for m in (LIVE.get("mon"), PROBE):
                if m:
                    m.close()
            print("dashboard stopped", flush=True)
            os._exit(0)                         # skip rclpy's atexit teardown (it aborts with threads alive)
        loop.call_later(2.0, finish)
    signal.signal(signal.SIGINT, bye)
    signal.signal(signal.SIGTERM, bye)
    tornado.ioloop.IOLoop.current().start()


if __name__ == "__main__":
    main()
