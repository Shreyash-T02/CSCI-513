"""Hardware-ID report from one robot bag: geometry, command response, stopping, sensors.

    python -m hwid.report <bag dir or .db3> [--json out.json]

Every number comes from a sensor that is independent of the command where possible:
turn response from the IMU gyro, forward travel from the lidar range to the wall ahead,
geometry from the robot's own static TF. `/odom_raw` is checked for simply echoing the
command (then it is not evidence of motion); `/odom` is checked the same way.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass, field

import numpy as np

from hwid.rosbag2 import Bag


@dataclass
class Step:
    kind: str            # "turn" or "forward"
    t: float
    before: float
    after: float
    t10: float = math.nan
    t50: float = math.nan
    t90: float = math.nan
    steady: float = math.nan
    travel_m: float = math.nan
    expected_m: float = math.nan


@dataclass
class Report:
    duration_s: float
    topics: dict
    cmd_topic: str | None
    cmd_interval_ms: dict = field(default_factory=dict)
    geometry: dict = field(default_factory=dict)
    steps: list = field(default_factory=list)
    stops: list = field(default_factory=list)
    odom_echoes_cmd: dict = field(default_factory=dict)
    max_cmd: dict = field(default_factory=dict)
    battery_v: list = field(default_factory=list)
    suggested: dict = field(default_factory=dict)
    not_measured: list = field(default_factory=list)


def _edges(t: np.ndarray, v: np.ndarray):
    for e in np.where(np.abs(np.diff(v)) > 1e-6)[0] + 1:
        yield t[e], v[e - 1], v[e]


def _crossings(t, y, t_edge, before, after):
    m = t > t_edge
    frac = (y[m] - before) / (after - before)
    out = []
    for p in (0.1, 0.5, 0.9):
        k = np.where(frac >= p)[0]
        out.append(t[m][k[0]] - t_edge if len(k) else math.nan)
    return out


def geometry(bag: Bag) -> dict:
    static = [tr for _, msg in bag.messages("/tf_static") for tr in msg]
    wheels = [tr for tr in static if "wheel" in tr.child]
    g: dict = {}
    if len(wheels) >= 4:
        xs = np.array([w.xyz[0] for w in wheels])
        ys = np.array([w.xyz[1] for w in wheels])
        g["wheelbase_m"] = float(xs.max() - xs.min())
        g["track_m"] = float(ys.max() - ys.min())
        g["wheel_radius_m"] = float(np.median([w.xyz[2] for w in wheels]))
    lidar = [tr for tr in static if tr.child.endswith("lidar_frame")]
    if lidar:
        g["lidar_yaw_deg"] = math.degrees(lidar[0].yaw)
    pts = [tr.xyz[:2] for tr in static if tr.parent in ("base_link", "base_footprint")]
    if pts:
        g["links_reach_m"] = float(max(math.hypot(*p) for p in pts))
    return g


def report(path, lidar_yaw_deg: float | None = None) -> Report:
    """`lidar_yaw_deg` overrides the lidar mounting when the bag has no static TF."""
    bag = Bag(path)
    counts = bag.counts()
    rep = Report(round(bag.duration, 2),
                 {k: {"type": v[0], "count": v[1], "rate_hz": round(v[2], 1)}
                  for k, v in counts.items()},
                 next((k for k, v in counts.items()
                       if v[0] == "geometry_msgs/msg/Twist" and "cmd_vel" in k), None))
    rep.geometry = geometry(bag)
    if rep.cmd_topic is None:
        rep.not_measured.append("no cmd_vel topic: command response cannot be measured")
        return rep

    cmd = np.array([(t, m.vx, m.wz) for t, m in bag.messages(rep.cmd_topic)])
    dt = np.diff(cmd[:, 0]) * 1e3
    rep.cmd_interval_ms = {"median": round(float(np.median(dt)), 1), "max": round(float(dt.max()), 1)}
    rep.max_cmd = {"forward_mps": float(np.abs(cmd[:, 1]).max()),
                   "turn_radps": float(np.abs(cmd[:, 2]).max())}

    # Turns: IMU gyro z, bias removed using the first second before any command.
    imu = np.array([(t, m.gz) for t, m in bag.messages("/imu")])
    if len(imu):
        quiet = imu[:, 0] < max(cmd[0, 0], 1.0)
        g = imu[:, 1] - (imu[quiet, 1].mean() if quiet.any() else 0.0)
        g = np.convolve(g, np.ones(5) / 5, mode="same")
        for te, a, b in _edges(cmd[:, 0], cmd[:, 2]):
            s = Step("turn", float(te), float(a), float(b), *_crossings(imu[:, 0], g, te, a, b))
            win = (imu[:, 0] > te + 1.0) & (imu[:, 0] < te + 2.0)
            nxt = cmd[(cmd[:, 0] > te) & (np.abs(cmd[:, 2] - b) > 1e-6), 0]
            if win.any() and (not len(nxt) or nxt[0] > te + 2.0):
                s.steady = float(g[win].mean())
            rep.steps.append(s)

    # Forward: lidar range along the robot's forward axis (lidar yaw from static TF).
    if lidar_yaw_deg is not None:
        rep.geometry["lidar_yaw_deg"] = lidar_yaw_deg
    fwd = -math.radians(rep.geometry.get("lidar_yaw_deg", 0.0))
    rng = []
    for t, m in bag.messages("/scan"):
        r = np.array(m.ranges)
        ang = m.angle_min + m.angle_inc * np.arange(len(r))
        d = np.abs((ang - fwd + math.pi) % (2 * math.pi) - math.pi)
        ok = (d < math.radians(10)) & np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
        rng.append((t, np.median(r[ok]) if ok.any() else math.nan))
    rng = np.array(rng)
    # Forward response: integrate the IMU accelerometer (bias from the quiet start) along
    # whichever horizontal axis carries the motion. Noisy, so a step only counts if the
    # integrated speed change has the right sign and is within 50% of the commanded one.
    acc = np.array([(t, m.ax, m.ay) for t, m in bag.messages("/imu")])
    acc_bias = acc[acc[:, 0] < max(cmd[0, 0], 1.0), 1:].mean(0) if len(acc) else None
    for te, a, b in _edges(cmd[:, 0], cmd[:, 1]):
        s = Step("forward", float(te), float(a), float(b))
        if acc_bias is not None:
            m = (acc[:, 0] > te - 0.2) & (acc[:, 0] < te + 1.2)
            t = acc[m, 0]
            vel = np.cumsum((acc[m, 1:] - acc_bias) * np.diff(t, prepend=t[0])[:, None], axis=0)
            vel -= vel[np.argmin(np.abs(t - te))]
            ax_i = int(np.argmax(np.abs(vel[-1])))
            dv = vel[:, ax_i]
            # The sign convention of the IMU axis is unknown, so orient it by the command.
            dv = dv * np.sign(dv[-1]) * np.sign(b - a)
            if 0.5 <= abs(dv[-1]) / abs(b - a) <= 1.5:
                s.t10, s.t50, s.t90 = _crossings(t, a + dv, te, a, b)
        if a == 0 and b != 0 and len(rng):
            later = cmd[(cmd[:, 0] > te) & (cmd[:, 1] == 0), 0]
            t_end = later[0] if len(later) else cmd[-1, 0]
            pre = rng[(rng[:, 0] > te - 0.5) & (rng[:, 0] < te), 1]
            post = rng[(rng[:, 0] > t_end + 0.3) & (rng[:, 0] < t_end + 0.8), 1]
            if len(pre) and len(post):
                s.travel_m = float(np.nanmedian(pre) - np.nanmedian(post))
                s.expected_m = float(b * (t_end - te))
        rep.steps.append(s)

    # Stops: travel after a forward command drops to zero, from the lidar range (odometry is
    # wheel-command based and stops in one sample, so it cannot show this).
    if len(rng):
        for te, a, b in _edges(cmd[:, 0], cmd[:, 1]):
            if a != 0 and b == 0:
                at = rng[(rng[:, 0] > te - 0.15) & (rng[:, 0] < te + 0.05), 1]
                settled = rng[(rng[:, 0] > te + 0.6) & (rng[:, 0] < te + 1.2), 1]
                if len(at) and len(settled):
                    drift = (np.nanmedian(at) - np.nanmedian(settled)) * np.sign(a)
                    rep.stops.append({"t": round(float(te), 2), "from_mps": float(a),
                                      "drift_cm": round(float(drift) * 100, 1)})

    # Do the odometry topics just echo the command? Echo = they reach the step in less than
    # one command period, faster than any physical response.
    period = float(np.median(np.diff(cmd[:, 0])))
    for topic in ("/odom_raw", "/odom"):
        o = np.array([(t, m.vx) for t, m in bag.messages(topic)])
        if len(o):
            lags = [_crossings(o[:, 0], o[:, 1], te, a, b)[1]
                    for te, a, b in _edges(cmd[:, 0], cmd[:, 1])]
            rep.odom_echoes_cmd[topic] = bool(np.nanmax(lags) < period)

    bat = [m for _, m in bag.messages("/ros_robot_controller/battery")]
    if bat:
        rep.battery_v = [round(min(bat) / 1000, 2), round(max(bat) / 1000, 2)]

    halves = [s.t50 for s in rep.steps if not math.isnan(s.t50)]
    if halves:
        # t_act: time until the robot has made half of a commanded change (dead time plus
        # ramp), the median over every start and stop, rounded to a 0.05 s step.
        rep.suggested["vehicle.t_act"] = round(round(float(np.median(halves)) / 0.05) * 0.05, 2)
    if "wheelbase_m" in rep.geometry:
        rep.suggested["vehicle.wheelbase"] = round(rep.geometry["wheelbase_m"], 3)
    if rep.max_cmd["forward_mps"] < 0.3:
        rep.not_measured += ["v_max (top speed): bag only commands "
                             f"{rep.max_cmd['forward_mps']:.2f} m/s",
                             "a_max / a_brake: needs full-speed starts and hard stops"]
    rep.not_measured.append("network latency: needs ping or a two-machine run")
    return rep


def to_markdown(rep: Report) -> str:
    L = [f"# Hardware-ID report ({rep.duration_s} s)", "", "| Topic | Type | Count | Rate (Hz) |",
         "|---|---|---:|---:|"]
    L += [f"| `{k}` | `{v['type']}` | {v['count']} | {v['rate_hz']} |" for k, v in rep.topics.items()]
    L += ["", f"Command topic: `{rep.cmd_topic}`, interval {rep.cmd_interval_ms} ms, max {rep.max_cmd}",
          f"Geometry (static TF): {json.dumps({k: round(v, 4) for k, v in rep.geometry.items()})}",
          f"Odometry echoes the command (not evidence of motion): {rep.odom_echoes_cmd}", f"Battery (V): {rep.battery_v}", "",
          "| Step | t (s) | from->to | 10% (ms) | 50% (ms) | 90% (ms) | steady | travel / expected (cm) |",
          "|---|---:|---|---:|---:|---:|---:|---|"]
    f = lambda x, k=1e3: "-" if x is None or math.isnan(x) else f"{x * k:.0f}"
    for s in rep.steps:
        tr = "-" if math.isnan(s.travel_m) else f"{s.travel_m*100:.1f} / {s.expected_m*100:.1f}"
        st = "-" if math.isnan(s.steady) else f"{s.steady:+.3f}"
        L.append(f"| {s.kind} | {s.t:.2f} | {s.before:+.2f}->{s.after:+.2f} | {f(s.t10)} | "
                 f"{f(s.t50)} | {f(s.t90)} | {st} | {tr} |")
    L += ["", f"Stops: {rep.stops}", f"Suggested params: {rep.suggested}",
          "Not measured: " + "; ".join(rep.not_measured)]
    return "\n".join(L)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("bag")
    ap.add_argument("--json")
    ap.add_argument("--lidar-yaw", type=float, default=None,
                    help="lidar mounting yaw in degrees if the bag has no /tf_static (JetAuto: 180)")
    a = ap.parse_args(argv)
    rep = report(a.bag, a.lidar_yaw)
    print(to_markdown(rep))
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(asdict(rep), fh, indent=2, default=float)


if __name__ == "__main__":
    main()
