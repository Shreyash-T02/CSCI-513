"""Status bar data: battery % and time left, Jetson load, Wi-Fi, and per-topic rates.

Pure Python (no ROS), so it is unit tested on a laptop. Settings: twin_dashboard.yaml.
"""
from __future__ import annotations

import collections
import os
import re
import shutil
import subprocess
import threading
import time


# ------------------------------------------------------------------ battery
def percent_from_voltage(v: float, curve) -> float:
    """Pack voltage -> % from the discharge table [[volts, %], ...] (any order), clamped."""
    pts = sorted((float(a), float(b)) for a, b in curve)
    if v <= pts[0][0]:
        return pts[0][1]
    if v >= pts[-1][0]:
        return pts[-1][1]
    for (v0, p0), (v1, p1) in zip(pts, pts[1:]):
        if v0 <= v <= v1:
            return p0 + (p1 - p0) * (v - v0) / (v1 - v0)
    return pts[-1][1]


class Battery:
    """Smoothed battery % with load filtering and a time-left estimate.

    Samples taken while the motors are (or just were) commanded are skipped, because the pack
    voltage sags under load. % comes from the median voltage over `smooth_s`; the discharge rate
    is a least-squares line through the resting % over `rate_window_s`.
    """

    def __init__(self, cfg):
        self.c = cfg
        self.raw = collections.deque()          # (t, volts) resting samples for smoothing
        self.hist = collections.deque()         # (t, %) for the discharge rate
        self.last_load = -1e9
        self.v_last = None
        self.lock = threading.RLock()           # added from the control loop, read from test threads

    def motors_active(self, t: float) -> None:
        self.last_load = t

    def add(self, t: float, volts: float) -> None:
        with self.lock:
            self.v_last = volts
            if t - self.last_load < self.c["load_hold_s"]:
                return
            self.raw.append((t, volts))
            while self.raw and t - self.raw[0][0] > self.c["smooth_s"]:
                self.raw.popleft()
            self.hist.append((t, self.percent()))
            while self.hist and t - self.hist[0][0] > self.c["rate_window_s"]:
                self.hist.popleft()

    def volts(self):
        with self.lock:
            if not self.raw:
                return self.v_last
            vs = sorted(v for _, v in self.raw)
            return vs[len(vs) // 2]

    def percent(self):
        v = self.volts()
        return None if v is None else percent_from_voltage(v, self.c["curve"])

    def rate_pct_per_min(self):
        with self.lock:
            if len(self.hist) < 3 or self.hist[-1][0] - self.hist[0][0] < self.c["rate_min_span_s"]:
                return None
            n = len(self.hist)
            mt = sum(t for t, _ in self.hist) / n
            mp = sum(p for _, p in self.hist) / n
            var = sum((t - mt) ** 2 for t, _ in self.hist)
            if var <= 0:
                return None
            return 60.0 * sum((t - mt) * (p - mp) for t, p in self.hist) / var

    def minutes_left(self):
        r, p = self.rate_pct_per_min(), self.percent()
        if r is None or p is None or r >= -1e-3:
            return None
        return p / -r

    def level(self):
        v = self.volts()
        if v is None:
            return "unknown"
        return "critical" if v < self.c["critical_v"] else "low" if v < self.c["low_v"] else "ok"

    def view(self):
        with self.lock:
            p, m, r = self.percent(), self.minutes_left(), self.rate_pct_per_min()
            return {"volts": None if self.volts() is None else round(self.volts(), 2),
                    "volts_now": None if self.v_last is None else round(self.v_last, 2),
                    "percent": None if p is None else round(p), "minutes_left": None if m is None else round(m),
                    "pct_per_min": None if r is None else round(r, 3), "level": self.level()}


# ------------------------------------------------------------------ topic rates
class Rates:
    """Message rate (Hz over the last 2 s) and age of the last message, per name."""

    def __init__(self, window: float = 2.0):
        self.window = window
        self.t = collections.defaultdict(collections.deque)
        self.lock = threading.Lock()

    def tick(self, name: str, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        with self.lock:
            d = self.t[name]
            d.append(now)
            while d and now - d[0] > self.window:
                d.popleft()

    def get(self, name: str, now: float | None = None):
        now = time.monotonic() if now is None else now
        with self.lock:
            d = self.t.get(name)
            if not d:
                return {"hz": 0.0, "age": None}
            recent = [x for x in d if now - x <= self.window]
            hz = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 1 and recent[-1] > recent[0] else 0.0
            if len(recent) == 1:
                hz = 1.0 / self.window
            return {"hz": round(hz, 1), "age": round(now - d[-1], 2)}


def dot(rate, expected_hz: float, ok_fraction: float, stale_s: float) -> str:
    """green / amber / red for one sensor."""
    age = rate["age"]
    stale = max(stale_s, 2.5 / expected_hz) if expected_hz > 0 else stale_s
    if age is None or age > stale:
        return "red"
    # slow topics (<= 2 Hz): a 2 s window holds too few messages for a rate, so only freshness counts
    return "green" if rate["hz"] >= ok_fraction * expected_hz or expected_hz <= 2 else "amber"


# ------------------------------------------------------------------ Jetson + Wi-Fi
_TEGRA_RAM = re.compile(r"RAM (\d+)/(\d+)MB")
_TEGRA_CPU = re.compile(r"CPU \[([^\]]*)\]")
_TEGRA_GPU = re.compile(r"GR3D_FREQ (\d+)%")
_TEGRA_TEMP = re.compile(r"(CPU|cpu)@([\d.]+)C")


def parse_tegrastats(line: str):
    out = {}
    m = _TEGRA_RAM.search(line)
    if m:
        out["ram_used_mb"], out["ram_total_mb"] = int(m.group(1)), int(m.group(2))
    m = _TEGRA_CPU.search(line)
    if m:
        loads = [int(x.split("%")[0]) for x in m.group(1).split(",") if "%" in x]
        out["cpu_pct"] = round(sum(loads) / len(loads)) if loads else None
    m = _TEGRA_GPU.search(line)
    if m:
        out["gpu_pct"] = int(m.group(1))
    m = _TEGRA_TEMP.search(line)
    if m:
        out["temp_c"] = float(m.group(2))
    return out


def wifi_dbm(iface: str, path: str = "/proc/net/wireless"):
    try:
        for line in open(path):
            if line.strip().startswith(iface + ":"):
                return float(line.split()[3].rstrip("."))
    except (OSError, IndexError, ValueError):
        pass
    return None


def wifi_bars(dbm, thresholds) -> int:
    if dbm is None:
        return 0
    return sum(1 for t in thresholds if dbm >= t)


class Jetson:
    """CPU / GPU / RAM / temperature / power mode. tegrastats when present, else /proc and /sys."""

    def __init__(self, cfg):
        self.c = cfg
        self.v = {}
        self._cpu_prev = None
        self.proc = None
        if shutil.which(cfg["tegrastats"].split()[0]):
            print(f"+ {cfg['tegrastats']} --interval 1000")
            self.proc = subprocess.Popen(cfg["tegrastats"].split() + ["--interval", "1000"],
                                         stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
            threading.Thread(target=self._read, daemon=True).start()
        try:
            self.power_mode = subprocess.run(["bash", "-c", cfg["power_mode_cmd"]], capture_output=True,
                                             text=True, timeout=5).stdout.strip() or None
        except Exception:
            self.power_mode = None

    def _read(self):
        for line in self.proc.stdout:
            self.v.update(parse_tegrastats(line))

    def _proc(self):
        v = {}
        try:
            f = [int(x) for x in open("/proc/stat").readline().split()[1:]]
            idle, total = f[3] + f[4], sum(f)
            if self._cpu_prev:
                di, dt = idle - self._cpu_prev[0], total - self._cpu_prev[1]
                v["cpu_pct"] = round(100 * (1 - di / dt)) if dt else None
            self._cpu_prev = (idle, total)
            mem = {l.split(":")[0]: int(l.split()[1]) for l in open("/proc/meminfo")}
            v["ram_total_mb"] = mem["MemTotal"] // 1024
            v["ram_used_mb"] = (mem["MemTotal"] - mem.get("MemAvailable", mem["MemFree"])) // 1024
        except (OSError, KeyError, ValueError):
            try:
                v["cpu_pct"] = round(100 * os.getloadavg()[0] / (os.cpu_count() or 1))
            except OSError:
                pass
        temps = []
        for z in range(10):
            try:
                temps.append(int(open(f"/sys/class/thermal/thermal_zone{z}/temp").read()) / 1000)
            except (OSError, ValueError):
                break
        if temps:
            v["temp_c"] = round(max(temps), 1)
        for g in ("/sys/devices/gpu.0/load", "/sys/devices/platform/gpu.0/load"):
            try:
                v["gpu_pct"] = round(int(open(g).read()) / 10)
                break
            except (OSError, ValueError):
                pass
        return v

    def view(self):
        v = dict(self.v) if self.proc else self._proc()
        v["power_mode"] = self.power_mode
        dbm = wifi_dbm(self.c["wifi_iface"])
        v["wifi_dbm"], v["wifi_bars"] = dbm, wifi_bars(dbm, self.c["wifi_bars_dbm"])
        return v

    def close(self):
        if self.proc:
            self.proc.terminate()
