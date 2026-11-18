"""Drive the Hiwonder JetAuto around the USC campus with the keyboard.

    macOS:          mjpython drive_usc.py            (1:10 map by default; MuJoCo's viewer needs mjpython on macOS)
    Linux/Windows:  python drive_usc.py
    Options:        --scene usc_drive_pointcloud_1to10.xml (adds the LiDAR overlay)
                    --scene usc_drive.xml (real-scale map)   --prefix car0_
                    other scales: python scale_map.py 14  then  --scene usc_drive_1to14.xml

Keys (click the MuJoCo window first). Speeds latch, like ROS teleop_twist_keyboard:
    Up / Down      forward speed +/- 0.1 m/s
    Left / Right   turn left / right  +/- 0.3 rad/s
    -  /  =        strafe left / right +/- 0.1 m/s   (mecanum wheels)
    Space          stop
    9              respawn at the start
    8              camera: chase -> top-down on car -> whole campus (scroll zooms in every view)
    7              building name labels on/off
  (Letters and 0-5 are MuJoCo's own viewer shortcuts, so they're not used for driving.)

Commands (type in this terminal, then Enter):
    v VX VY WZ           set body-frame velocity (m/s, m/s, rad/s)
    stop
    goto RTH             teleport next to a building (USC code, id like B042, or part of the name)
    goto X Y [YAW_DEG]   teleport to map coordinates (map metres, +x east, +y north)
    where                pose, nearest building, closest lidar return
    help
"""
import argparse
import csv
import math
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np

from jetauto_sim import JetAuto

KEY_UP, KEY_DOWN, KEY_LEFT, KEY_RIGHT, KEY_SPACE = 265, 264, 263, 262, 32
KEY_MINUS, KEY_EQUAL, KEY_7, KEY_8, KEY_9 = 45, 61, 55, 56, 57
V_MAX, W_MAX = 1.0, 2.0


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Driver:
    def __init__(self, m, d, prefix):
        self.m, self.d = m, d
        self.bot = JetAuto(m, d, prefix=prefix, n_beams=180)
        self.root = m.body(prefix + "jetauto")
        self.cmd = np.zeros(3)                                    # vx, vy, wz (body frame)
        self.lock = threading.Lock()
        self.cam_mode = 0                                         # 0 chase, 1 top-down, 2 free
        self.labels = True
        self.msg, self.msg_t = "", 0.0
        self.min_range = np.inf
        self.colliding = False
        try:
            self.S = float(m.numeric("map_scale").data[0])      # e.g. 0.1 for the 1:10 map
        except KeyError:
            self.S = 1.0
        self.buildings = list(csv.DictReader(open("usc_buildings.csv")))
        for b in self.buildings:                                  # CSV is real metres -> map frame
            b["x_m"], b["y_m"], b["height_m"] = (str(float(b[k]) * self.S) for k in ("x_m", "y_m", "height_m"))
        self.start = self.bot.pose
        self._own = set(self.bot.own_geoms.tolist())
        self._geomgroup = np.array([1, 1, 0, 1, 0, 0], np.uint8)   # collision geoms only

    # ------------------------------------------------------------------ state changes
    def say(self, text):
        print(text)
        self.msg, self.msg_t = text, time.time()

    def set_cmd(self, vx=None, vy=None, wz=None):
        with self.lock:
            if vx is not None: self.cmd[0] = np.clip(vx, -V_MAX, V_MAX)
            if vy is not None: self.cmd[1] = np.clip(vy, -V_MAX, V_MAX)
            if wz is not None: self.cmd[2] = np.clip(wz, -W_MAX, W_MAX)
            self.cmd = np.round(self.cmd, 2)

    def teleport(self, x, y, yaw):
        fp, fq = self.root.pos.copy(), self.root.quat.copy()
        fyaw = 2 * math.atan2(fq[3], fq[0])
        c, s = math.cos(-fyaw), math.sin(-fyaw)
        dx, dy = x - fp[0], y - fp[1]
        b = self.bot
        self.d.qpos[b.xy_adr:b.xy_adr + 2] = [c * dx - s * dy, s * dx + c * dy]
        self.d.qpos[b.yaw_adr] = wrap(yaw - fyaw)
        self.d.qvel[:] = 0
        self.set_cmd(0, 0, 0)
        mujoco.mj_forward(self.m, self.d)

    def free_spot_near(self, x, y):
        """A spot outside the building at (x, y): walk out along 16 directions until 0.6 m clearance."""
        z, S = 0.13, self.S
        clear = max(0.6 * S, 0.3)                                 # the car itself needs ~0.3 m whatever the scale
        for dist_out in np.arange(2.0 * S, 40.0 * S, max(1.0 * S, 0.1)):
            for k in range(16):
                a = 2 * np.pi * k / 16
                p = np.array([x + dist_out * np.cos(a), y + dist_out * np.sin(a), z])
                if self._clear(p, clear) and self._clear(p + [0, 0, 0.1], clear):
                    return p[0], p[1], a
        return None

    def _clear(self, p, r):
        g = np.zeros(1, np.int32)
        for k in range(12):
            a = 2 * np.pi * k / 12
            v = np.array([np.cos(a), np.sin(a), 0.0])
            dd = mujoco.mj_ray(self.m, self.d, p, v, self._geomgroup, 1, -1, g)
            if g[0] >= 0 and g[0] not in self._own and dd < r:
                return False
        # inside a building? a ray straight up hits the roof's underside only from inside
        dd = mujoco.mj_ray(self.m, self.d, p, np.array([0, 0, 1.0]), self._geomgroup, 1, -1, g)
        return not (g[0] >= 0 and g[0] not in self._own)

    def find_building(self, q):
        ql = q.lower()
        for b in self.buildings:
            if ql in (b["code"].lower(), b["id"].lower()) or ql in b["code"].lower().split("/"):
                return b
        hits = [b for b in self.buildings if ql in b["name"].lower()]
        return min(hits, key=lambda b: len(b["name"])) if hits else None

    # ------------------------------------------------------------------ keyboard
    def on_key(self, key):
        vx, vy, wz = self.cmd
        if key == KEY_UP: self.set_cmd(vx=vx + 0.1)
        elif key == KEY_DOWN: self.set_cmd(vx=vx - 0.1)
        elif key == KEY_LEFT: self.set_cmd(wz=wz + 0.3)
        elif key == KEY_RIGHT: self.set_cmd(wz=wz - 0.3)
        elif key == KEY_MINUS: self.set_cmd(vy=vy + 0.1)
        elif key == KEY_EQUAL: self.set_cmd(vy=vy - 0.1)
        elif key == KEY_SPACE: self.set_cmd(0, 0, 0)
        elif key == KEY_9:
            self.teleport(*self.start)
            self.say("respawned at start")
        elif key == KEY_8:
            self.cam_mode = (self.cam_mode + 1) % 3
            self.say(["camera: chase (scroll to zoom)", "camera: top-down on car (scroll to zoom)",
                      "camera: whole campus (scroll zoom, drag rotate, right-drag pan)"][self.cam_mode])
        elif key == KEY_7:
            self.labels = not self.labels
            self.say(f"building labels {'on' if self.labels else 'off'}")

    # ------------------------------------------------------------------ terminal
    def console(self):
        while True:
            try:
                line = input().strip()
            except EOFError:
                return
            if not line:
                continue
            p = line.split()
            try:
                if p[0] == "v" and len(p) == 4:
                    self.set_cmd(float(p[1]), float(p[2]), float(p[3]))
                    self.say(f"cmd_vel = {self.cmd.tolist()}")
                elif p[0] == "stop":
                    self.set_cmd(0, 0, 0)
                    self.say("stopped")
                elif p[0] == "goto" and len(p) >= 3 and _isnum(p[1]) and _isnum(p[2]):
                    yaw = math.radians(float(p[3])) if len(p) > 3 else self.bot.pose[2]
                    self.pending = (float(p[1]), float(p[2]), yaw)
                elif p[0] == "goto" and len(p) >= 2:
                    b = self.find_building(" ".join(p[1:]))
                    if not b:
                        self.say(f"no building matches '{' '.join(p[1:])}'")
                        continue
                    spot = self.free_spot_near(float(b["x_m"]), float(b["y_m"]))
                    if spot is None:
                        self.say("couldn't find a free spot next to it")
                        continue
                    self.pending = spot
                    self.say(f"teleport next to {b['code'] or b['id']} {b['name']}")
                elif p[0] == "where":
                    x, y, yaw = self.bot.pose
                    nb = min(self.buildings, key=lambda b: (float(b["x_m"]) - x) ** 2 + (float(b["y_m"]) - y) ** 2)
                    real = f" (real {x / self.S:.1f}, {y / self.S:.1f} m)" if self.S != 1.0 else ""
                    print(f"pose x={x:.2f} y={y:.2f}{real} yaw={math.degrees(yaw):.0f} deg | near {nb['code'] or nb['id']} "
                          f"{nb['name']} | closest lidar return {self.min_range:.2f} m")
                elif p[0] == "help":
                    print(__doc__)
                else:
                    print("unknown command; type help")
            except Exception as e:  # keep the console alive
                print("error:", e)

    pending = None

    # ------------------------------------------------------------------ viewer overlays
    def update_camera(self, cam):
        """Sets each view once when you switch to it; after that scroll/drag zoom and move it freely."""
        x, y, yaw = self.bot.pose
        first = getattr(self, "_cam_applied", None) != self.cam_mode
        self._cam_applied = self.cam_mode
        if self.cam_mode == 2:                                   # whole campus, free camera
            if first:
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                cam.lookat[:] = [0.0, 0.0, 0.0]
                cam.distance, cam.elevation, cam.azimuth = 1100.0 * self.S, -70.0, 90.0
            return
        if cam.type != mujoco.mjtCamera.mjCAMERA_TRACKING or first:
            cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            cam.trackbodyid = self.root.id
            if self.cam_mode == 0:
                cam.distance, cam.elevation = 2.6, -18.0
            else:
                cam.distance, cam.elevation = max(45.0 * self.S, 5.0), -89.0
        if self.cam_mode == 0:                                   # chase: swing round behind the car
            target = math.degrees(yaw) + 180.0
            cam.azimuth += wrap(math.radians(target - cam.azimuth)) * 180 / np.pi * 0.08

    def draw_labels(self, scn):
        scn.ngeom = 0
        if not self.labels:
            return
        x, y, _ = self.bot.pose
        for b in self.buildings:
            bx, by = float(b["x_m"]), float(b["y_m"])
            if (bx - x) ** 2 + (by - y) ** 2 > (90.0 * self.S) ** 2 or scn.ngeom >= scn.maxgeom:
                continue
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.05, 0, 0]),
                                np.array([bx, by, float(b["height_m"]) + 3.0 * self.S]), np.eye(3).flatten(),
                                np.array([1, 1, 1, 0.01], np.float32))
            g.label = f"{b['code']}  {b['name']}" if b["code"] else (b["name"] or b["id"])
            scn.ngeom += 1

    def hud(self):
        x, y, yaw = self.bot.pose
        vx, vy, wz = self.cmd
        left = ("Up/Down\nLeft/Right\n- / =\nSpace\n9 / 8 / 7\nmouse")
        right = ("speed +/-\nturn\nstrafe\nstop\nrespawn / camera / labels\nscroll = zoom")
        status = (f"cmd  vx {vx:+.1f}  vy {vy:+.1f}  wz {wz:+.1f}\n"
                  f"pos  x {x:7.2f}  y {y:7.2f}  yaw {math.degrees(yaw):4.0f}\n"
                  f"map  1:{1 / self.S:g}\n"
                  f"lidar closest {self.min_range:5.2f} m" + ("\nCOLLISION" if self.colliding else ""))
        texts = [(mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, left, right),
                 (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPRIGHT, status, "")]
        if self.msg and time.time() - self.msg_t < 3.0:
            texts.append((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMRIGHT, self.msg, ""))
        return texts


def _isnum(s):
    try:
        float(s)
        return True
    except ValueError:
        return False


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    import os
    ap.add_argument("--scene", default="usc_drive_1to10.xml" if os.path.exists("usc_drive_1to10.xml") else "usc_drive.xml")
    ap.add_argument("--prefix", default="car0_")
    a = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(a.scene)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    drv = Driver(m, d, a.prefix)
    threading.Thread(target=drv.console, daemon=True).start()
    print(__doc__)

    with mujoco.viewer.launch_passive(m, d, key_callback=drv.on_key) as v:
        has_text = hasattr(v, "set_texts")
        last_ui, last_scan = 0.0, 0.0
        while v.is_running():
            t0 = time.time()
            with v.lock():
                if drv.pending is not None:
                    drv.teleport(*drv.pending)
                    drv.pending = None
                # 20 ms of physics per loop, real time
                for _ in range(int(round(0.02 / m.opt.timestep))):
                    drv.bot.cmd_vel(*drv.cmd)
                    mujoco.mj_step(m, d)
                drv.colliding = any((c.geom1 in drv._own) != (c.geom2 in drv._own) for c in d.contact[:d.ncon])
                if t0 - last_scan > 0.2:
                    last_scan = t0
                    s = drv.bot.scan()
                    drv.min_range = float(s.min()) if np.isfinite(s).any() else np.inf
                drv.update_camera(v.cam)
                if t0 - last_ui > 0.25:
                    last_ui = t0
                    drv.draw_labels(v.user_scn)
                    if has_text:
                        v.set_texts(drv.hud())
            v.sync()
            time.sleep(max(0.0, 0.02 - (time.time() - t0)))


if __name__ == "__main__":
    main()
