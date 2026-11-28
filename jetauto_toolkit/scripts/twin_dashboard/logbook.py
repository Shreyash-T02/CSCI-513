"""Session logging on the SSD: one folder per dashboard session with
events.jsonl (every state change / warning / error with a human-readable why), sensors.csv
(downsampled), the config snapshot and the git commits. Settings: `logging` in the yaml.
"""
from __future__ import annotations

import collections
import csv
import json
import shutil
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path

SENSOR_COLS = ["time", "battery_v", "battery_pct", "minutes_left", "cpu_pct", "gpu_pct", "ram_used_mb",
               "temp_c", "wifi_dbm", "mode", "armed", "estop", "pose_x", "pose_y", "pose_yaw",
               "twin_x", "twin_y", "twin_yaw", "cmd_vx", "cmd_vy", "cmd_wz", "divergence_m", "pose_age_s", "slam_age_s"]


def git_info(path: Path):
    def g(*a):
        try:
            return subprocess.run(["git", "-C", str(path), *a], capture_output=True, text=True, timeout=5).stdout.strip()
        except Exception:
            return ""
    return {"commit": g("rev-parse", "HEAD"), "branch": g("rev-parse", "--abbrev-ref", "HEAD"),
            "dirty": bool(g("status", "--porcelain"))}


class Logbook:
    def __init__(self, root: Path, name: str, config_path: Path, repos: dict, disk_warn_percent: float):
        self.dir = root / f"{datetime.now():%Y%m%d_%H%M%S}_{name}"
        self.dir.mkdir(parents=True, exist_ok=True)
        shutil.copy(config_path, self.dir / config_path.name)
        (self.dir / "git.json").write_text(json.dumps({k: git_info(p) for k, p in repos.items()}, indent=2))
        self.lock = threading.Lock()
        self.events = open(self.dir / "events.jsonl", "a")
        self.recent = collections.deque(maxlen=200)
        self.csv_f = open(self.dir / "sensors.csv", "w", newline="")
        self.csv = csv.DictWriter(self.csv_f, fieldnames=SENSOR_COLS, extrasaction="ignore")
        self.csv.writeheader()
        self.disk_warn = disk_warn_percent
        self.root = root

    def event(self, source: str, severity: str, why: str, **data):
        e = {"t": round(time.time(), 3), "time": datetime.now().strftime("%H:%M:%S"), "source": source,
             "severity": severity, "why": why}
        if data:
            e["data"] = data
        with self.lock:
            self.events.write(json.dumps(e, default=str) + "\n")
            self.events.flush()
            self.recent.append(e)
        print(f"[{e['time']}] {severity.upper():5s} {source}: {why}", flush=True)
        return e

    def sensors(self, row: dict):
        row = dict(row, time=datetime.now().isoformat(timespec="seconds"))
        with self.lock:
            self.csv.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in row.items()})
            self.csv_f.flush()

    def disk(self):
        u = shutil.disk_usage(self.root)
        pct = 100.0 * u.used / u.total
        return {"percent": round(pct, 1), "free_gb": round(u.free / 1e9, 1), "warn": pct > self.disk_warn}

    def close(self):
        with self.lock:
            self.events.close()
            self.csv_f.close()
