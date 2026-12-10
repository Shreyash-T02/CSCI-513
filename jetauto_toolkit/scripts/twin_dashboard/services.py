"""Robot software started from the dashboard (relay_slam.sh, camera, coord dashboard), so the
terminal only runs twin_dashboard.sh. Each service runs in its own process group: Stop and
dashboard exit reach every child (ros2 launch does not always pass signals on).
Settings: `services` in twin_dashboard.yaml.
"""
from __future__ import annotations

import collections
import os
import signal
import subprocess
import threading
import time
from pathlib import Path


class Service:
    def __init__(self, sdef, toolkit: Path, env_prefix: str, fake: bool, log_dir: Path | None, on_event):
        self.d = sdef
        self.name = sdef["name"]
        self.cwd = toolkit / sdef.get("cwd", ".")
        self.env_prefix = env_prefix
        self.disabled = fake and sdef.get("robot_only", False)
        self.log = collections.deque(maxlen=400)
        self.proc = None
        self.started_at = None
        self.exit_code = None
        self.external = False
        self.log_dir = log_dir
        self.on_event = on_event

    @property
    def cmd(self):
        return self.d["cmd"]

    def state(self):
        if self.disabled:
            return "robot only"
        if self.proc and self.proc.poll() is None:
            return "running"
        if self.external:
            return "running (started elsewhere)"
        if self.exit_code is not None:
            return f"exited ({self.exit_code})"
        return "stopped"

    def start(self):
        if self.disabled or (self.proc and self.proc.poll() is None) or self.external:
            return False
        line = f"+ cd {self.cwd} && {self.cmd}"
        print(line, flush=True)
        self.log.append(line)
        self.exit_code = None
        self.proc = subprocess.Popen(["bash", "-c", f"{self.env_prefix}cd {self.cwd} && exec {self.cmd}"],
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                     start_new_session=True, bufsize=1)
        self.started_at = time.time()
        self.on_event("services", "info", f"{self.name} started: {self.cmd}")
        threading.Thread(target=self._read, daemon=True).start()
        return True

    def _read(self):
        f = open(self.log_dir / f"service_{self.name}.log", "a") if self.log_dir else None
        for line in self.proc.stdout:
            line = line.rstrip()
            self.log.append(line)
            if f:
                f.write(line + "\n")
                f.flush()
        self.exit_code = self.proc.wait()
        if f:
            f.close()
        self.on_event("services", "warn" if self.exit_code not in (0, -15, 143, 130) else "info",
                      f"{self.name} exited with code {self.exit_code}")

    def stop(self, timeout=8.0):
        if not self.proc or self.proc.poll() is not None:
            return
        print(f"+ kill -INT -{self.proc.pid}   ({self.name})", flush=True)
        for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 3.0), (signal.SIGKILL, 1.0)):
            try:
                os.killpg(self.proc.pid, sig)
            except ProcessLookupError:
                return
            try:
                self.proc.wait(timeout=wait)
                return
            except subprocess.TimeoutExpired:
                continue

    def view(self, lines=0):
        v = {"name": self.name, "title": self.d.get("title", self.name), "cmd": self.cmd,
             "cwd": str(self.cwd), "state": self.state(), "autostart": self.d.get("autostart", False)}
        if lines:
            v["log"] = list(self.log)[-lines:]
        return v


class Services:
    def __init__(self, defs, toolkit, env_prefix, fake, log_dir, on_event):
        self.list = [Service(d, toolkit, env_prefix, fake, log_dir, on_event) for d in defs]
        self.by = {s.name: s for s in self.list}

    def refresh_external(self, node_names):
        names = set(node_names)
        for s in self.list:
            mine = s.proc is not None and s.proc.poll() is None
            s.external = not mine and any(n in names for n in s.d.get("running_if_nodes", []))

    def autostart(self):
        for s in self.list:
            if s.d.get("autostart") and s.start():
                time.sleep(1.0)

    def stop_all(self):
        for s in reversed(self.list):
            s.stop()
