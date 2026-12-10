"""Why does the robot spin in place during a coordination run? Collects the evidence.

    ./spin_diag.sh turn                          # moves the robot: short turns in place, checks signs
    ./spin_diag.sh watch --scenario hil_cross_2  # passive: run beside a dashboard run, then Ctrl+C

On a mecanum robot coord_agent always sends yaw_rate = -k_head * heading_error (clamped to
yaw_rate_max by hw_adapter), even when the forward speed is 0. That loop only settles if
  1. +angular.z on /controller/cmd_vel really turns the robot left (CCW, ROS convention),
  2. the pose yaw (TF map -> base_footprint) turns the same way as the robot, and
  3. the pose keeps updating while the robot turns.
If any of them fails, the heading error never shrinks and the robot turns forever.
`turn` checks 1 and 2 directly; `watch` checks all three during a real run, plus how far the
robot was from its path heading at the start and whether another node also drives the motors.
Settings: the `spin_diag` section of coord_dashboard.yaml. Results: <results>/<time>_spin_diag_<mode>/.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
TOOLKIT = HERE.parents[1]
CFG = yaml.safe_load(open(HERE / "coord_dashboard.yaml"))
D = CFG["spin_diag"]


def tk(p):
    p = Path(p)
    return p if p.is_absolute() else TOOLKIT / p


REPO = Path(os.environ["COORD_REPO"]) if os.environ.get("COORD_REPO") else tk(CFG["paths"]["repo"])
RESULTS = Path(os.environ["COORD_RESULTS"]) if os.environ.get("COORD_RESULTS") else tk(CFG["paths"]["results"])
COLS = ["t", "cmd_vx", "cmd_vy", "cmd_wz", "agent_speed", "agent_yaw_rate", "gyro_z",
        "map_yaw", "map_age", "odom_yaw", "car_x", "car_y", "car_yaw", "car_age",
        "e_head", "e_lat", "lock_state", "cbf_status"]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ------------------------------------------------------------------ analysis (no ROS needed)
def _arr(rows, k):
    return np.array([np.nan if r[k] is None else float(r[k]) for r in rows])


def _same_sign(a, b, thr):
    m = (np.abs(a) > thr) & (np.abs(b) > thr) & np.isfinite(a) & np.isfinite(b)
    return (float(np.mean(np.sign(a[m]) == np.sign(b[m]))) if m.sum() >= 5 else None), int(m.sum())


def analyze_watch(rows, cfg=D):
    """Verdicts from a `watch` recording: list of dicts with the COLS keys (None = not seen yet)."""
    out, verdicts = {}, []
    if len(rows) < 10:
        return {"verdicts": ["not enough samples: was the run going while watch was recording?"]}
    t = _arr(rows, "t")
    dt = float(np.median(np.diff(t)))
    lag = max(int(round(cfg["actuator_lag_s"] / dt)), 0)
    thr = cfg["min_rate"]
    cmd, gyro = _arr(rows, "cmd_wz"), _arr(rows, "gyro_z")
    map_yaw, e_head = _arr(rows, "map_yaw"), _arr(rows, "e_head")

    # 1. does the robot turn the way it is told? (command now vs gyro one actuator lag later)
    c_l, g_l = (cmd[:-lag], gyro[lag:]) if lag else (cmd, gyro)
    out["cmd_vs_gyro_same_sign"], out["cmd_vs_gyro_samples"] = _same_sign(c_l, g_l, thr)

    # 2. does the pose yaw turn the way the robot turns? 3. does it keep updating?
    ok = np.isfinite(map_yaw)
    tf_rate = np.full_like(map_yaw, np.nan)
    if ok.sum() > 2:
        uy = np.unwrap(map_yaw[ok])
        tf_rate[ok] = np.gradient(uy, t[ok])
    out["pose_vs_gyro_same_sign"], out["pose_vs_gyro_samples"] = _same_sign(tf_rate, gyro, thr)
    turning = (np.abs(gyro) > thr) & np.isfinite(tf_rate)
    out["pose_rate_over_gyro_rate"] = (float(np.median(np.abs(tf_rate[turning])) / np.median(np.abs(gyro[turning])))
                                       if turning.sum() >= 5 else None)
    age = _arr(rows, "map_age")
    car_age = _arr(rows, "car_age")
    out["pose_age_p95_s"] = float(np.nanpercentile(age, 95)) if np.isfinite(age).any() else None
    out["pose_age_max_s"] = float(np.nanmax(age)) if np.isfinite(age).any() else None
    out["car0_odom_age_max_s"] = float(np.nanmax(car_age)) if np.isfinite(car_age).any() else None

    # 4. heading error: start, worst, and whether turning makes it worse
    eh = e_head[np.isfinite(e_head)]
    out["e_head_start_deg"] = float(np.degrees(eh[0])) if len(eh) else None
    out["e_head_max_deg"] = float(np.degrees(np.max(np.abs(eh)))) if len(eh) else None
    out["e_head_zero_crossings"] = int(np.sum(np.diff(np.sign(eh[np.abs(eh) > np.radians(2)])) != 0)) if len(eh) > 1 else 0
    m = np.isfinite(e_head[:-1]) & np.isfinite(e_head[1:]) & (np.abs(cmd[:-1]) > thr)
    grows = np.diff(np.abs(e_head))[m] > 0
    out["e_head_grows_while_turning"] = float(np.mean(grows)) if m.sum() >= 5 else None
    g = np.where(np.isfinite(gyro), gyro, 0.0)
    out["net_rotation_deg"] = float(np.degrees(np.sum(g[:-1] * np.diff(t))))
    out["abs_rotation_deg"] = float(np.degrees(np.sum(np.abs(g[:-1]) * np.diff(t))))
    out["samples"], out["duration_s"] = len(rows), float(t[-1] - t[0])

    s = cfg["sign_ok_fraction"]
    if out["cmd_vs_gyro_same_sign"] is not None and out["cmd_vs_gyro_same_sign"] < 1 - s:
        verdicts.append("TURN SIGN INVERTED: +angular.z on /controller/cmd_vel turns the robot clockwise. "
                        "The heading loop becomes positive feedback and the robot spins until stopped.")
    if out["pose_vs_gyro_same_sign"] is not None and out["pose_vs_gyro_same_sign"] < 1 - s:
        verdicts.append("POSE YAW INVERTED: TF map->base_footprint yaw turns opposite to the gyro. "
                        "The agent corrects the wrong way, so the robot keeps turning.")
    if out["pose_rate_over_gyro_rate"] is not None and out["pose_rate_over_gyro_rate"] < cfg["frozen_ratio"]:
        verdicts.append(f"POSE NOT FOLLOWING THE TURN: pose yaw changes at {out['pose_rate_over_gyro_rate']:.0%} of the "
                        "gyro rate. The heading error never shrinks, so the same turn command repeats.")
    if out["pose_age_max_s"] is not None and out["pose_age_max_s"] > cfg["stale_pose_s"]:
        verdicts.append(f"STALE POSE: TF map->base_footprint was up to {out['pose_age_max_s']:.2f} s old "
                        f"(p95 {out['pose_age_p95_s']:.2f} s). coord_agent keeps steering on an old heading.")
    if out["e_head_start_deg"] is not None and abs(out["e_head_start_deg"]) > cfg["misaligned_deg"]:
        verdicts.append(f"START MISALIGNED: the robot faced {out['e_head_start_deg']:+.0f} deg off its path heading at the start "
                        "(robot moved or rotated after SLAM started, or wrong map_yaw). Turning to align is expected.")
    if out["e_head_grows_while_turning"] is not None and out["e_head_grows_while_turning"] > s:
        verdicts.append("HEADING ERROR GROWS WHILE TURNING: the loop makes things worse (see the sign checks above).")
    if out["e_head_zero_crossings"] >= cfg["oscillation_crossings"]:
        verdicts.append(f"OSCILLATION: heading error crossed zero {out['e_head_zero_crossings']} times. "
                        "Gain k_head too high for the actuator + pose delay.")
    if not verdicts:
        verdicts.append("No spin cause found in this recording. Check the CSV and the bag.")
    out["verdicts"] = verdicts
    return out


def analyze_turn(pulses, cfg=D):
    """Verdicts from `turn`: one dict per pulse with cmd_deg, gyro_deg, map_deg, odom_deg."""
    verdicts = []
    for p in pulses:
        # the gyro is checked against the command; the poses against what the robot really did (gyro)
        g = p.get("gyro_deg")
        turned = g is not None and abs(g) >= cfg["turn_min_deg"]
        p["gyro_deg_ok"] = bool(np.sign(g) == np.sign(p["cmd_deg"])) if turned else None
        for k in ("map_deg", "odom_deg"):
            v = p.get(k)
            p[k + "_ok"] = (None if not turned or v is None or abs(v) < cfg["turn_min_deg"]
                            else bool(np.sign(v) == np.sign(g)))
    g = [p["gyro_deg_ok"] for p in pulses if p["gyro_deg_ok"] is not None]
    mp = [p["map_deg_ok"] for p in pulses if p["map_deg_ok"] is not None]
    od = [p["odom_deg_ok"] for p in pulses if p["odom_deg_ok"] is not None]
    if not g:
        verdicts.append("ROBOT DID NOT TURN (gyro saw almost nothing): motor driver, relay or e-stop?")
    elif not all(g):
        verdicts.append("TURN SIGN INVERTED: a +angular.z command turned the robot clockwise (gyro).")
    else:
        verdicts.append("Turn sign OK: +angular.z turns the robot left (CCW), as ROS expects.")
    if mp and not all(mp):
        verdicts.append("POSE YAW INVERTED: TF map->base_footprint yaw turned opposite to the gyro (the real turn).")
    elif not mp:
        verdicts.append("POSE DID NOT FOLLOW THE TURN: TF map->base_footprint yaw barely changed.")
    if od and not all(od):
        verdicts.append("ODOM YAW INVERTED: TF odom->base_footprint (Hiwonder EKF) turned the wrong way.")
    for p in pulses:
        if p.get("map_deg") is not None and p.get("gyro_deg") and abs(p["gyro_deg"]) >= cfg["turn_min_deg"]:
            r = p["map_deg"] / p["gyro_deg"]
            if 0 <= r < cfg["frozen_ratio"]:
                verdicts.append(f"POSE LAGS: for {p['cmd_deg']:+.0f} deg commanded, the pose turned {p['map_deg']:+.0f} deg "
                                f"but the gyro {p['gyro_deg']:+.0f} deg.")
    return verdicts


# ------------------------------------------------------------------ ROS side
def make_node(scenario):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Imu
    from tf2_ros import Buffer, TransformException, TransformListener

    class Diag(Node):
        def __init__(self):
            super().__init__("spin_diag")
            self.latest = {k: None for k in COLS}
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            self.tracker = None
            if scenario:
                from coord_ros.bridge import LaneTracker
                sys.path.insert(0, str(REPO))
                from fastsim.scenarios import load_scenario
                sc = load_scenario(scenario)
                self.tracker = LaneTracker(sc.paths[next(c for c in sc.cars if c.id == 0).path])
            self.create_subscription(Twist, D["cmd_topic"], self.on_twist, 10)
            self.create_subscription(Imu, D["imu_topic"], self.on_imu, qos_profile_sensor_data)
            self.create_subscription(Odometry, "/car0/odom", self.on_car, qos_profile_sensor_data)
            try:
                from coord_msgs.msg import AgentDiag, DriveCmd
                self.create_subscription(DriveCmd, "/car0/cmd", self.on_drive, 10)
                self.create_subscription(AgentDiag, "/car0/diag", self.on_diag, 10)
            except ImportError:
                self.get_logger().warn("coord_msgs not built: /car0/cmd and /car0/diag not recorded")
            self.pub = self.create_publisher(Twist, D["cmd_topic"], 1)
            self._car_t = None
            self._Twist, self._Time, self._TfErr = Twist, Time, TransformException

        def now_s(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_twist(self, m):
            self.latest.update(cmd_vx=m.linear.x, cmd_vy=m.linear.y, cmd_wz=m.angular.z)

        def on_imu(self, m):
            self.latest["gyro_z"] = m.angular_velocity.z

        def on_drive(self, m):
            self.latest.update(agent_speed=m.speed, agent_yaw_rate=m.yaw_rate)

        def on_diag(self, m):
            self.latest.update(lock_state=m.lock_state, cbf_status=m.cbf_status)

        def on_car(self, m):
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            x, y = m.pose.pose.position.x, m.pose.pose.position.y
            self.latest.update(car_x=x, car_y=y, car_yaw=yaw)
            self._car_t = time.monotonic()
            if self.tracker is not None:
                _, e_lat, e_head = self.tracker.locate(x, y, yaw)
                self.latest.update(e_head=e_head, e_lat=e_lat)

        def yaw_of(self, parent, child):
            try:
                tr = self.tf.lookup_transform(parent, child, self._Time())
            except self._TfErr:
                return None, None
            q = tr.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            st = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            return yaw, self.now_s() - st

        def sample(self, t):
            r = dict(self.latest)
            r["t"] = t
            r["map_yaw"], r["map_age"] = self.yaw_of(D["map_frame"], D["base_frame"])
            r["odom_yaw"], _ = self.yaw_of(D["odom_frame"], D["base_frame"])
            r["car_age"] = None if self._car_t is None else time.monotonic() - self._car_t
            return r

        def drive(self, wz):
            m = self._Twist()
            m.angular.z = float(wz)
            self.pub.publish(m)

        def cmd_publishers(self):
            return [f"{i.node_namespace.rstrip('/')}/{i.node_name}"
                    for i in self.get_publishers_info_by_topic(D["cmd_topic"]) if i.node_name != "spin_diag"]

    rclpy.init()
    return rclpy, Diag()


def spin_for(rclpy, node, seconds, every=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
        if every:
            every()


def run_turn(out_dir):
    rclpy, node = make_node(None)
    print("Waiting for TF map->base_footprint and /imu (relay_slam.sh must be running) ...")
    spin_for(rclpy, node, 3.0)
    s = node.sample(0.0)
    if s["map_yaw"] is None or s["gyro_z"] is None:
        sys.exit(f"missing: {'TF map->base_footprint ' if s['map_yaw'] is None else ''}"
                 f"{'/imu' if s['gyro_z'] is None else ''}. Start ./relay_slam.sh first.")
    others = node.cmd_publishers()
    if others:
        sys.exit(f"other nodes publish {D['cmd_topic']}: {others}. Stop them (dashboard run, teleop) first.")
    wz, dur = D["turn_rate"], D["turn_s"]
    print(f"The robot will turn in place: {wz:+.2f} rad/s for {dur} s, then {-wz:+.2f} rad/s for {dur} s "
          f"(about {math.degrees(wz * dur):.0f} deg each way). Clear ~0.5 m around it.")
    input("Press Enter to start (Ctrl+C to cancel) ... ")
    rows, pulses, t0 = [], [], time.monotonic()
    try:
        for sign in (+1, -1):
            spin_for(rclpy, node, 0.5)
            a = node.sample(time.monotonic() - t0)
            gyro_int, map_track, odom_track = 0.0, [a["map_yaw"]], [a["odom_yaw"]]
            last = time.monotonic()
            end = last + dur + D["settle_s"]
            while time.monotonic() < end:
                now = time.monotonic()
                node.drive(sign * wz if now < end - D["settle_s"] else 0.0)
                spin_for(rclpy, node, 1.0 / D["sample_hz"])
                r = node.sample(time.monotonic() - t0)
                rows.append(r)
                if r["gyro_z"] is not None:
                    gyro_int += r["gyro_z"] * (time.monotonic() - last)
                last = time.monotonic()
                map_track.append(r["map_yaw"])
                odom_track.append(r["odom_yaw"])
            unw = lambda tr: (float(np.degrees(np.unwrap([y for y in tr if y is not None])[-1]
                                               - np.unwrap([y for y in tr if y is not None])[0]))
                              if sum(y is not None for y in tr) > 1 else None)
            p = {"cmd_deg": math.degrees(sign * wz * dur), "gyro_deg": math.degrees(gyro_int),
                 "map_deg": unw(map_track), "odom_deg": unw(odom_track)}
            pulses.append(p)
            print(f"  commanded {p['cmd_deg']:+6.1f} deg | gyro {p['gyro_deg']:+6.1f} | "
                  f"TF map {p['map_deg'] if p['map_deg'] is None else round(p['map_deg'], 1)} | "
                  f"TF odom {p['odom_deg'] if p['odom_deg'] is None else round(p['odom_deg'], 1)}")
    finally:
        for _ in range(5):
            node.drive(0.0)
            time.sleep(0.02)
    verdicts = analyze_turn(pulses)
    save(out_dir, rows, {"mode": "turn", "pulses": pulses, "verdicts": verdicts})
    rclpy.shutdown()


def run_watch(out_dir, scenario, record_bag):
    bag = None
    if record_bag:
        cmd = ["ros2", "bag", "record", "-o", str(out_dir / "bag")] + D["bag_topics"]
        print("+ " + " ".join(cmd))
        bag = subprocess.Popen(cmd, stdout=open(out_dir / "bag.log", "w"), stderr=subprocess.STDOUT,
                               start_new_session=True)
    rclpy, node = make_node(scenario)
    print("Recording. Start the run from the dashboard now; Ctrl+C here when the robot has spun "
          "for a while (or the run ended).")
    rows, t0 = [], time.monotonic()
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    last_print = 0.0
    while not stop:
        spin_for(rclpy, node, 1.0 / D["sample_hz"])
        r = node.sample(time.monotonic() - t0)
        rows.append(r)
        if r["t"] - last_print >= 1.0:
            last_print = r["t"]
            f = lambda k, d=1, scale=1.0: "-" if r[k] is None else f"{r[k] * scale:+.{d}f}"
            print(f"t={r['t']:5.1f}s  cmd wz {f('cmd_wz', 2)}  agent yaw_rate {f('agent_yaw_rate', 2)}  "
                  f"gyro {f('gyro_z', 2)}  e_head {f('e_head', 0, 57.2958)} deg  pose age {f('map_age', 2)} s  "
                  f"lock {r['lock_state'] or '-'}  pubs {len(node.cmd_publishers())}")
    pubs = node.cmd_publishers()
    if bag is not None:
        os.killpg(bag.pid, signal.SIGINT)
        bag.wait(timeout=10)
    res = analyze_watch(rows)
    res["mode"], res["scenario"], res["cmd_vel_publishers_at_end"] = "watch", scenario, pubs
    if len(pubs) > 1:
        res["verdicts"].insert(0, f"MORE THAN ONE NODE DRIVES THE MOTORS: {pubs}. Stop teleop / the other dashboard.")
    save(out_dir, rows, res)
    rclpy.shutdown()


def save(out_dir, rows, res):
    with open(out_dir / "samples.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=COLS)
        w.writeheader()
        w.writerows(rows)
    (out_dir / "result.json").write_text(json.dumps(res, indent=2, default=str))
    print("\n== spin diagnosis")
    for v in res["verdicts"]:
        print(" -", v)
    print(f"Saved: {out_dir}/ (samples.csv, result.json{', bag/' if (out_dir / 'bag').exists() else ''})")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["turn", "watch"])
    ap.add_argument("--scenario", default="hil_cross_2",
                    help="watch: scenario the dashboard is running (name or path to a _robot yaml)")
    ap.add_argument("--no-bag", action="store_true", help="watch: skip the rosbag")
    a = ap.parse_args()
    scen = a.scenario
    robot_file = tk(CFG["paths"]["robot_scenarios"]) / f"{scen}.yaml"
    if robot_file.exists():
        scen = str(robot_file)
    out_dir = RESULTS / f"{datetime.now():%Y%m%d_%H%M%S}_spin_diag_{a.mode}"
    out_dir.mkdir(parents=True, exist_ok=True)
    if a.mode == "turn":
        run_turn(out_dir)
    else:
        run_watch(out_dir, scen, not a.no_bag)


if __name__ == "__main__":
    main()
