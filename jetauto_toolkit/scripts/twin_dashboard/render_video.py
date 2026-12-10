#!/usr/bin/env python3
"""Render one video per CSCI-513 scenario on the 1:10 USC campus twin, for editing in Final Cut.

Each video: the whole campus with a title card -> the camera flies down to the road at the
scenario's site -> lanes, conflict box and stop lines fade in -> the run (JetAuto = car 0, ghost
cars as tinted copies of it, lock ring under every car, live HUD) -> the result card.

The run is the same engine as a twin test on the dashboard (scenario_run.py: the team's fastsim
world, every car on coord_core CBF + lease lock, measured Nov 8 Wi-Fi delays), simulated first
and then filmed frame by frame with MuJoCo's offscreen renderer, so the video is smooth at any
frame rate and nothing is hand-animated. Settings: render_video.yaml next to this file.

    python3 render_video.py                      # every scenario in render_video.yaml
    python3 render_video.py --only campus_cross_2 --quick   # small, fast preview of one
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
TOOLKIT = HERE.parent.parent
sys.path.insert(0, str(HERE))

from geometry import compose, inverse, wrap  # noqa: E402
from scenario_run import ScenarioRun  # noqa: E402

LOCK_TEXT = {"NONE": "approaching", "IDLE": "approaching", "WAITING_ACKS": "asking for the box",
             "GRANTED": "granted: going", "INSIDE": "in the box", "RELEASED": "through"}


def find_repo():
    for c in (os.environ.get("COORD_REPO"), TOOLKIT.parent, TOOLKIT / "CSCI-513-hil", TOOLKIT / "CSCI-513"):
        if c and (Path(c) / "coord_core").is_dir() and (Path(c) / "fastsim").is_dir():
            return Path(c)
    sys.exit("CSCI-513 code (coord_core, fastsim) not found; set COORD_REPO")


def rgb(h, a=1.0):
    h = h.lstrip("#")
    return [int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)] + [a]


def ease(u):
    u = min(max(u, 0.0), 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * u)


def lerp(a, b, u):
    return a + (b - a) * u


# ------------------------------------------------------------------------ simulation
def simulate(repo, dcfg, rcfg, name):
    tests = dcfg["tests"]
    f = TOOLKIT / tests["robot_scenarios"] / f"{name}.yaml"
    d = tests["delay"]
    delay = f"trace:{repo / d[6:]}" if d.startswith("trace:") and not d[6:].startswith("/") else d
    run = ScenarioRun(repo, str(f) if f.exists() else name, rcfg["variant"], delay, "none", int(rcfg["seed"]),
                      {"vehicle.v_max": float(tests["v_max"])})
    steps = []
    while not run.done:
        cars, _ = run.step()
        steps.append((run.k * run.dt, cars))
    return run, steps


def placement(run, site):
    b = next(iter(run.sc.boxes.values()))
    centre = ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2, 0.0)
    return compose((site["x"], site["y"], math.radians(site["yaw_deg"])), inverse(centre))


def state_at(steps, t):
    """Cars at sim time t, positions interpolated between control steps (smooth at any fps)."""
    times = [s[0] for s in steps]
    i = int(np.searchsorted(times, t))
    if i <= 0:
        return steps[0][1]
    if i >= len(steps):
        return steps[-1][1]
    (t0, a), (t1, b) = steps[i - 1], steps[i]
    u = (t - t0) / max(t1 - t0, 1e-9)
    out = []
    for ca, cb in zip(a, b):
        c = dict(cb if u > 0.5 else ca)
        c["x"] = lerp(ca["x"], cb["x"], u)
        c["y"] = lerp(ca["y"], cb["y"], u)
        c["yaw"] = ca["yaw"] + wrap(cb["yaw"] - ca["yaw"]) * u
        c["v"] = lerp(ca["v"], cb["v"], u)
        out.append(c)
    return out


# ------------------------------------------------------------------------ renderer
class Film:
    def __init__(self, dcfg, rcfg, W, H):
        import mujoco
        from twin import Twin
        self.mj = mujoco
        self.twin = Twin(dcfg["twin"], TOOLKIT)
        m = self.twin.m
        m.vis.global_.offwidth, m.vis.global_.offheight = max(W, m.vis.global_.offwidth), max(H, m.vis.global_.offheight)
        self.r = mujoco.Renderer(m, H, W, max_geom=m.ngeom + 6000)
        self.W, self.H = W, H
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.opt = mujoco.MjvOption()
        groups = dcfg["twin"].get("visible_groups", [0, 1, 2])
        for g in range(6):
            self.opt.geomgroup[g] = 1 if g in groups else 0
        mujoco.mj_forward(m, self.twin.d)
        self.trees = np.array([i for i in range(m.ngeom) if m.body(int(m.geom_bodyid[i])).name.startswith("tree")], int)
        self.tree_xy = self.twin.d.geom_xpos[self.trees, :2].copy()
        self.rgba0 = m.geom_rgba.copy()
        cam = rcfg["camera"]
        self.ri = None
        if cam.get("inset"):
            iw = int(W * float(cam["inset_size"])) // 2 * 2
            self.ri = mujoco.Renderer(m, iw * 9 // 16, iw, max_geom=m.ngeom + 6000)
            self.icam = mujoco.MjvCamera()
            self.icam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.cam_cfg = cam
        self.cur = self.r
        self.robot_geoms = set(np.where(np.isin(m.geom_bodyid, self.twin.dyn_bodies))[0].tolist())
        st = rcfg["style"]
        self.car_colors, self.lock_colors = st["car_colors"], st["lock_colors"]
        self.st = st

    def see_through(self, pts, dist, alpha):
        """Trees within dist of these points drawn see-through (only the rendering; physics untouched)."""
        m = self.twin.m
        m.geom_rgba[:] = self.rgba0
        if dist <= 0 or not len(self.trees):
            return
        pts = np.asarray(pts, float)
        d = np.min(np.hypot(self.tree_xy[:, None, 0] - pts[None, :, 0], self.tree_xy[:, None, 1] - pts[None, :, 1]), axis=1)
        near = self.trees[d < dist]
        m.geom_rgba[near, 3] = alpha

    # ---- scene helpers
    def _add(self, gtype, size, pos, mat, rgba):
        scn = self.cur.scene
        if scn.ngeom >= scn.maxgeom:
            return None
        g = scn.geoms[scn.ngeom]
        self.mj.mjv_initGeom(g, gtype, np.asarray(size, float), np.asarray(pos, float),
                             np.asarray(mat, float).reshape(9), np.asarray(rgba, np.float32))
        g.category = self.mj.mjtCatBit.mjCAT_DECOR
        scn.ngeom += 1
        return g

    @staticmethod
    def _rz(yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])

    def flat(self, cx, cy, yaw, length, width, rgba, z=0.012, h=0.002):
        self._add(self.mj.mjtGeom.mjGEOM_BOX, [length / 2, width / 2, h], [cx, cy, z], self._rz(yaw), rgba)

    def segment(self, a, b, width, rgba, z=0.012):
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy)
        if L > 1e-6:
            self.flat((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, math.atan2(dy, dx), L + width, width, rgba, z)

    def disk(self, x, y, r, rgba, z=0.006):
        self._add(self.mj.mjtGeom.mjGEOM_CYLINDER, [r, 0.003, 0], [x, y, z], np.eye(3), rgba)

    def clone_robot(self, src_pose, dst_pose, tint, k=0.6):
        """Copy the robot's drawn geoms to another pose, tinted: a ghost car that looks like the robot."""
        scn = self.cur.scene
        n0 = scn.ngeom
        R = self._rz(dst_pose[2] - src_pose[2])
        sx, sy = src_pose[0], src_pose[1]
        for i in range(n0):
            g = scn.geoms[i]
            if g.objtype != self.mj.mjtObj.mjOBJ_GEOM or g.objid not in self.robot_geoms:
                continue
            p = R @ np.array([g.pos[0] - sx, g.pos[1] - sy, 0.0])
            col = [lerp(g.rgba[j], tint[j], k) for j in range(3)] + [1.0]
            ng = self._add(g.type, g.size, [p[0] + dst_pose[0], p[1] + dst_pose[1], g.pos[2]],
                           R @ np.asarray(g.mat).reshape(3, 3), col)
            if ng is None:
                return
            ng.dataid, ng.matid = g.dataid, -1
            ng.emission, ng.specular, ng.shininess = g.emission, g.specular, g.shininess

    # ---- camera
    def set_cam(self, lookat, distance, azimuth, elevation):
        self.cam.lookat[:] = [lookat[0], lookat[1], 0.0]
        self.cam.distance, self.cam.azimuth, self.cam.elevation = distance, azimuth, elevation

    def project(self, pts):
        """World points -> pixels with the camera MuJoCo just drew with (None if behind it)."""
        c = self.r.scene.camera[0]
        pos, fwd, up = np.array(c.pos), np.array(c.forward), np.array(c.up)
        right = np.cross(fwd, up)
        half_h = (c.frustum_top - c.frustum_bottom) / 2
        half_w = half_h * self.W / self.H
        out = []
        for p in pts:
            v = np.asarray(p, float) - pos
            z = v @ fwd
            if z <= 1e-6:
                out.append(None)
                continue
            x = (v @ right) * c.frustum_near / z
            y = (v @ up) * c.frustum_near / z
            out.append((self.W / 2 * (1 + x / half_w), self.H / 2 * (1 - (y - (c.frustum_top + c.frustum_bottom) / 2) / half_h)))
        return out

    # ---- one frame
    def frame(self, cars, geo, fade, inset=False):
        """cars in campus coordinates; geo = lanes/boxes/stops in campus coordinates; fade 0..1.
        inset: also draw the robot's chase camera into the bottom-right corner."""
        mj, tw = self.mj, self.twin
        c0 = next(c for c in cars if c["id"] == 0)
        p0 = (c0["x"], c0["y"], c0["yaw"])
        q = compose(inverse(tw.spawn), p0)
        tw.d.qpos[tw.qx], tw.d.qpos[tw.qy], tw.d.qpos[tw.qyaw] = q
        mj.mj_kinematics(tw.m, tw.d)
        img = self._draw(self.r, self.cam, cars, geo, fade, p0)
        self.inset_box = None
        if inset and self.ri is not None:
            c = self.cam_cfg
            self.icam.lookat[:] = [p0[0] + 0.6 * math.cos(p0[2]), p0[1] + 0.6 * math.sin(p0[2]), 0.1]
            self.icam.distance, self.icam.azimuth, self.icam.elevation = c["inset_distance"], math.degrees(p0[2]), c["inset_elevation"]
            small = self._draw(self.ri, self.icam, cars, geo, fade, p0)
            h, w = small.shape[:2]
            pad, bw = int(36 * self.H / 1080), 3
            x1, y1 = self.W - pad, self.H - pad
            img = img.copy()
            img[y1 - h - bw:y1 + bw, x1 - w - bw:x1 + bw] = (226, 232, 240)
            img[y1 - h:y1, x1 - w:x1] = small
            self.inset_box = (x1 - w, y1 - h, x1, y1)
        return img

    def _draw(self, r, cam, cars, geo, fade, p0):
        self.cur = r
        r.update_scene(self.twin.d, cam, self.opt)
        for c in cars:
            if c["id"] != 0:
                self.clone_robot(p0, (c["x"], c["y"], c["yaw"]), rgb(self.car_colors[c["id"] % 8]))
        if fade > 0:
            st = self.st
            box = rgb(st["box_color"], 0.22 * fade)
            for corners in geo["boxes"]:
                (x0, y0), (x1, y1), (x2, y2), (x3, y3) = corners
                cx, cy = (x0 + x2) / 2, (y0 + y2) / 2
                yaw = math.atan2(y1 - y0, x1 - x0)
                self.flat(cx, cy, yaw, math.hypot(x1 - x0, y1 - y0), math.hypot(x3 - x0, y3 - y0), box, z=0.008)
                for a, b in zip(corners, corners[1:] + corners[:1]):
                    self.segment(a, b, 0.03, rgb(st["box_color"], 0.9 * fade), z=0.014)
            for pid, pts in geo["paths"].items():
                col = rgb(self.car_colors[geo["path_car"].get(pid, 0) % 8], 0.75 * fade)
                for a, b in zip(pts, pts[1:]):
                    self.segment(a, b, st["lane_width_m"], col)
            for s in geo["stops"]:
                x, y = s["xy"]
                self.flat(x, y, s["yaw"] + math.pi / 2, 2 * geo["radius"] + 0.12, 0.05,
                          rgb(st["stop_color"], 0.95 * fade), z=0.016)
            for c in cars:
                self.disk(c["x"], c["y"], geo["radius"] + 0.03, rgb(self.car_colors[c["id"] % 8], 0.7 * fade), z=0.02)
                lc = self.lock_colors.get(c["lock"])
                if lc and not c["finished"]:
                    self.disk(c["x"], c["y"], geo["radius"] + 0.13, rgb(lc, 0.6 * fade), z=0.018)
        return r.render()


# ------------------------------------------------------------------------ 2-D overlays
class Ink:
    def __init__(self, font_path, W, H):
        from PIL import ImageFont
        self.s = H / 1080
        def f(size):
            try:
                return ImageFont.truetype(font_path, int(size * self.s))
            except Exception:
                return ImageFont.load_default()
        self.f = {k: f(v) for k, v in {"h1": 64, "h2": 34, "b": 26, "s": 22, "xs": 18}.items()}
        try:
            self.f["hb"] = ImageFont.truetype(font_path, int(30 * self.s), index=1)
        except Exception:
            self.f["hb"] = self.f["b"]

    def panel(self, d, box, a=190):
        d.rounded_rectangle(box, radius=int(14 * self.s), fill=(12, 16, 24, a), outline=(255, 255, 255, 40), width=1)


def car_name(i):
    return "Robot (JetAuto)" if i == 0 else f"Ghost {i}"


def draw_overlay(img, ink, film, *, title=None, what=None, sc_title=None, cars=None, t=None, speed=None,
                 total=None, labels=None, card=None, alpha=1.0, chapter=None):
    from PIL import Image, ImageDraw
    base = Image.fromarray(img).convert("RGBA")
    over = Image.new("RGBA", base.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(over)
    s, W, H = ink.s, film.W, film.H
    A = lambda v: int(v * alpha)
    if title:                                          # opening card
        x0, y0 = int(80 * s), int(H - 300 * s)
        ink.panel(d, (x0 - 30 * s, y0 - 30 * s, x0 + 1100 * s, y0 + 210 * s), A(200))
        d.text((x0, y0), chapter or "", font=ink.f["s"], fill=(148, 163, 184, A(255)))
        d.text((x0, y0 + 36 * s), title, font=ink.f["h1"], fill=(255, 255, 255, A(255)))
        d.text((x0, y0 + 120 * s), what or "", font=ink.f["h2"], fill=(203, 213, 225, A(255)))
    if cars is not None:                               # live HUD
        rows = len(cars)
        x0, y0 = int(36 * s), int(36 * s)
        ink.panel(d, (x0, y0, x0 + 560 * s, y0 + (118 + 40 * rows) * s), A(195))
        d.text((x0 + 22 * s, y0 + 16 * s), sc_title, font=ink.f["hb"], fill=(255, 255, 255, A(255)))
        d.text((x0 + 22 * s, y0 + 58 * s), f"t = {t:5.1f} s" + (f"   ·   {speed:g}× speed" if speed != 1 else "   ·   real time"),
               font=ink.f["s"], fill=(148, 163, 184, A(255)))
        for k, c in enumerate(sorted(cars, key=lambda c: c["id"])):
            y = y0 + (100 + 40 * k) * s
            col = tuple(int(v * 255) for v in rgb(film.car_colors[c["id"] % 8])[:3])
            d.ellipse((x0 + 22 * s, y + 6 * s, x0 + 42 * s, y + 26 * s), fill=col + (A(255),))
            d.text((x0 + 54 * s, y), car_name(c["id"]), font=ink.f["s"], fill=(226, 232, 240, A(255)))
            lc = film.lock_colors.get(c["lock"])
            txt = "finished" if c["finished"] else LOCK_TEXT.get(c["lock"], c["lock"])
            lcol = tuple(int(v * 255) for v in rgb(lc)[:3]) if lc and not c["finished"] else (148, 163, 184)
            d.text((x0 + 250 * s, y), txt, font=ink.f["s"], fill=lcol + (A(255),))
            d.text((x0 + 470 * s, y), f"{c['v']:.2f} m/s", font=ink.f["xs"], fill=(148, 163, 184, A(255)))
        # legend
        lx, ly = int(36 * s), int(H - 70 * s)
        items = [("lane", "#94a3b8"), ("conflict box", "#38bdf8"), ("stop line", "#ef4444"),
                 ("asking for the box", "#f5a524"), ("granted", "#22c55e"), ("in the box", "#3b82f6")]
        step = [34 * s + d.textlength(txt, font=ink.f["xs"]) + 28 * s for txt, _ in items]
        ink.panel(d, (lx, ly, lx + 18 * s + sum(step), ly + 44 * s), A(170))
        xx = lx + 18 * s
        for (txt, hx), dx in zip(items, step):
            col = tuple(int(v * 255) for v in rgb(hx)[:3])
            d.rounded_rectangle((xx, ly + 14 * s, xx + 26 * s, ly + 30 * s), radius=4, fill=col + (A(255),))
            d.text((xx + 34 * s, ly + 10 * s), txt, font=ink.f["xs"], fill=(226, 232, 240, A(255)))
            xx += dx
    if film.inset_box and not card:                    # caption of the robot's chase camera
        x0, y0, x1, _ = film.inset_box
        d.rounded_rectangle((x0, y0 - 34 * s, x0 + 230 * s, y0 - 4 * s), radius=int(6 * s), fill=(12, 16, 24, A(200)))
        d.text((x0 + 10 * s, y0 - 30 * s), "Robot chase camera", font=ink.f["xs"], fill=(255, 255, 255, A(255)))
    hud = (0, 0, 620 * s, (160 + 40 * len(cars)) * s) if cars is not None else None
    for (px, py), text, hx in labels or []:            # floating car labels (not over the inset or the HUD)
        if any(r and r[0] - 60 * s < px < r[2] + 60 * s and r[1] - 10 * s < py < r[3] + 50 * s
               for r in (film.inset_box, hud)):
            continue
        col = tuple(int(v * 255) for v in rgb(hx)[:3])
        tw = d.textlength(text, font=ink.f["xs"])
        bx, by = px - tw / 2 - 10 * s, py - 44 * s
        d.rounded_rectangle((bx, by, bx + tw + 20 * s, by + 30 * s), radius=int(8 * s), fill=(12, 16, 24, A(200)),
                            outline=col + (A(255),), width=max(1, int(2 * s)))
        d.text((bx + 10 * s, by + 5 * s), text, font=ink.f["xs"], fill=(255, 255, 255, A(255)))
    if card:                                           # result card
        d.rectangle((0, 0, W, H), fill=(0, 0, 0, A(110)))
        cw, ch = 860 * s, (300 + 44 * len(card["checks"])) * s
        x0, y0 = (W - cw) / 2, (H - ch) / 2
        ink.panel(d, (x0, y0, x0 + cw, y0 + ch), A(230))
        ok = card["pass"]
        vc = (34, 197, 94) if ok else (239, 68, 68)
        d.text((x0 + 40 * s, y0 + 30 * s), "PASS" if ok else "FAIL", font=ink.f["h1"], fill=vc + (A(255),))
        d.text((x0 + 230 * s, y0 + 52 * s), card["title"], font=ink.f["h2"], fill=(255, 255, 255, A(255)))
        for k, chk in enumerate(card["checks"]):
            y = y0 + (130 + 44 * k) * s
            col = (34, 197, 94) if chk["ok"] else (239, 68, 68)
            cx, cy, r = x0 + 58 * s, y + 16 * s, 12 * s           # drawn tick / cross: no font glyphs needed
            d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=col + (A(255),))
            lw = max(2, int(3 * s))
            if chk["ok"]:
                d.line([(cx - 6 * s, cy), (cx - 1.5 * s, cy + 5 * s), (cx + 6.5 * s, cy - 5 * s)], fill=(255, 255, 255, A(255)), width=lw)
            else:
                d.line([(cx - 5 * s, cy - 5 * s), (cx + 5 * s, cy + 5 * s)], fill=(255, 255, 255, A(255)), width=lw)
                d.line([(cx - 5 * s, cy + 5 * s), (cx + 5 * s, cy - 5 * s)], fill=(255, 255, 255, A(255)), width=lw)
            d.text((x0 + 84 * s, y), chk["name"], font=ink.f["b"],
                   fill=((187, 247, 208) if chk["ok"] else (254, 202, 202)) + (A(255),))
        y = y0 + (150 + 44 * len(card["checks"])) * s
        for line in card["lines"]:
            d.text((x0 + 44 * s, y), line, font=ink.f["s"], fill=(148, 163, 184, A(255)))
            y += 34 * s
    return np.asarray(Image.alpha_composite(base, over).convert("RGB"))


# ------------------------------------------------------------------------ black title cards
def card_image(W, H, lines, font_dir):
    """White-on-black card, lines centred: [(text, style, size, grey, gap_before)], style '', ' Bold', ' Italic'."""
    from PIL import Image, ImageDraw, ImageFont
    s = H / 1080
    img = Image.new("RGB", (W, H), (0, 0, 0))
    d = ImageDraw.Draw(img)
    rows = []
    for text, style, size, grey, gap in lines:
        try:
            f = ImageFont.truetype(f"{font_dir}{style}.ttf", int(size * s))
        except Exception:
            f = ImageFont.load_default()
        rows.append((text, f, (grey,) * 3, gap * s, d.textbbox((0, 0), text, font=f)[3]))
    y = (H - sum(r[3] + r[4] for r in rows)) / 2
    for text, f, col, gap, h in rows:
        y += gap
        d.text(((W - d.textlength(text, font=f)) / 2, y), text, font=f, fill=col)
        y += h
    return np.asarray(img)


def write_card(w, img, seconds, fps, fade=0.35):
    n, nf = int(seconds * fps), max(1, int(fade * fps))
    for k in range(n):
        a = min(1.0, (k + 1) / nf, (n - k) / nf)
        w.stdin.write((img if a >= 1 else (img * a).astype(np.uint8)).tobytes())


def scenario_card(film, rcfg, sc, n_cars, speed):
    c = rcfg["cards"]
    return card_image(film.W, film.H, [
        (sc["title"], " Bold", 88, 255, 0),
        (f"{sc['name']}  ·  {n_cars} cars: the JetAuto robot + {n_cars - 1} ghost car{'s' if n_cars > 2 else ''}", " Italic", 40, 200, 36),
        (sc["what"], "", 44, 255, 64),
        (c["model"], "", 38, 190, 40),
        (c["setting"].format(site=sc["site"]), "", 38, 190, 18),
        (f"Simulation  ·  measured Wi-Fi delays (Nov 8)  ·  {speed:g}× speed", " Italic", 36, 150, 46)], c["font"])


# ------------------------------------------------------------------------ one scenario -> one video
def open_writer(path, W, H, fps, rcfg):
    if rcfg["codec"] == "prores":
        enc = ["-c:v", "prores_ks", "-profile:v", "3", "-pix_fmt", "yuv422p10le"]
    else:
        enc = ["-c:v", "libx264", "-preset", "slow", "-crf", str(rcfg["crf"]), "-pix_fmt", "yuv420p",
               "-profile:v", "high", "-movflags", "+faststart"]
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
           "-r", str(fps), "-i", "-", *enc, str(path)]
    print("+ " + " ".join(cmd), flush=True)
    return subprocess.Popen(cmd, stdin=subprocess.PIPE)


def render_one(film, ink, repo, dcfg, rcfg, sc, idx, total, out_dir, quick, writer=None):
    """One scenario: card -> campus -> zoom -> run -> result. writer: append to that video (the reel)
    instead of writing <idx>_<name>.mp4."""
    t_wall = time.time()
    name = sc["name"]
    site = next(s for s in dcfg["tests"]["sites"] if s["name"] == sc["site"])
    run, steps = simulate(repo, dcfg, rcfg, name)
    res = run.result()
    C = placement(run, site)
    g = run.geometry()
    campus = lambda x, y, yaw=0.0: compose(C, (x, y, yaw))
    geo = {"radius": g["radius"],
           "paths": {k: [campus(x, y)[:2] for x, y in pts] for k, pts in g["paths"].items()},
           "path_car": {c["path"]: c["id"] for c in sorted(g["cars"], key=lambda c: -c["id"])},
           "boxes": [[campus(x, y)[:2] for x, y in ((b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3]))]
                     for b in g["boxes"].values()],
           "stops": [dict(s, xy=campus(*s["xy"])[:2], yaw=campus(*s["xy"], s["yaw"])[2]) for s in g["stops"]]}
    to_c = lambda cars: [dict(c, x=campus(c["x"], c["y"])[0], y=campus(c["x"], c["y"])[1],
                              yaw=campus(c["x"], c["y"], c["yaw"])[2]) for c in cars]

    # cameras: overview of the campus, fitted view of the scenario
    cam = rcfg["camera"]
    m = film.twin.m
    fov = math.radians(m.vis.global_.fovy)
    box_pts = [p for b in geo["boxes"] for p in b]

    def fit(cars):
        """Frame the conflict box and every car still driving (the robot always)."""
        pts = np.array(box_pts + [(c["x"], c["y"]) for c in cars if not c["finished"] or c["id"] == 0])
        c = (pts.min(0) + pts.max(0)) / 2
        R = float(np.max(np.hypot(*(pts - c).T))) + 2 * geo["radius"]
        return c, max(cam["run_min_distance"], cam["run_margin"] * R / math.tan(fov / 2))

    run_az = math.degrees(campus(*run.start0)[2]) + 90       # robot's lane runs left -> right on screen
    xy = film.twin.d.geom_xpos[:, :2]
    ov_centre = (xy.min(0) + xy.max(0)) / 2
    ov = (ov_centre, cam["overview_distance"], cam["overview_azimuth"], cam["overview_elevation"])
    centre, run_dist = fit(to_c(steps[0][1]))
    rv = (centre, run_dist, run_az, cam["run_elevation"])

    def cam_at(u):                                     # 0 = overview, 1 = run view
        e = ease(u)
        az = ov[2] + wrap(math.radians(rv[2] - ov[2])) * 180 / math.pi * e
        dist = math.exp(lerp(math.log(ov[1]), math.log(rv[1]), e))
        lk = [lerp(ov[0][i], rv[0][i], ease(min(1.0, u * 1.15))) for i in range(2)]
        film.set_cam(lk, dist, az, lerp(ov[3], rv[3], ease(u ** 0.8)))

    dense = [p for pts in geo["paths"].values() for a, b in zip(pts, pts[1:])
             for p in np.linspace(a, b, max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.5)))]
    film.see_through(dense, cam["see_through_m"], cam["tree_alpha"])
    fps = int(rcfg["fps"])
    t_end = steps[-1][0]
    speed = float(sc.get("speed", 1)) * (2 if quick else 1)
    if rcfg.get("fit_run_s"):                          # reel: every run squeezed to about this long
        speed = float(max(1, math.ceil(t_end / float(rcfg["fit_run_s"]))))
    n_ov, n_zoom, n_hold = (int(rcfg[k] * fps) for k in ("intro_overview_s", "intro_zoom_s", "intro_hold_s"))
    n_run = int(math.ceil(t_end / speed * fps)) + 1
    n_out = int(rcfg["outro_s"] * fps)
    ext = "mov" if rcfg["codec"] == "prores" else "mp4"
    path = out_dir / f"{idx:02d}_{name}.{ext}"
    w = writer or open_writer(path, film.W, film.H, fps, rcfg)
    n_card = int(float(rcfg.get("card_s", 0)) * fps)
    start = to_c(steps[0][1])
    chapter = f"CSCI-513 · scenario {idx} of {total} · {name} · USC campus 1:10 · {sc['site']}"
    hdr = dict(sc_title=sc["title"], speed=speed)

    def labels(cars, a):
        pts = film.project([(c["x"], c["y"], 0.42) for c in cars])
        return [(p, car_name(c["id"]), film.car_colors[c["id"] % 8]) for p, c in zip(pts, cars) if p] if a > 0 else []

    n_frames, last = 0, None
    try:
        if n_card:                                     # 0. black title card
            write_card(w, scenario_card(film, rcfg, sc, len(steps[0][1]), speed), n_card / fps, fps)
        for k in range(n_ov):                          # 1. whole campus + title
            cam_at(0.0)
            img = film.frame(start, geo, 0.0)
            w.stdin.write(draw_overlay(img, ink, film, title=sc["title"], what=sc["what"], chapter=chapter,
                                       alpha=min(1.0, k / (0.4 * fps))).tobytes())
        for k in range(n_zoom):                        # 2. fly down to the road
            u = k / max(n_zoom - 1, 1)
            cam_at(u)
            img = film.frame(start, geo, 0.0)
            w.stdin.write(draw_overlay(img, ink, film, title=sc["title"], what=sc["what"], chapter=chapter,
                                       alpha=max(0.0, 1 - u * 2.5)).tobytes())
        for k in range(n_hold):                        # 3. lanes / box / stop lines fade in
            cam_at(1.0)
            a = min(1.0, k / max(n_hold * 0.6, 1))
            img = film.frame(start, geo, a, inset=True)
            w.stdin.write(draw_overlay(img, ink, film, cars=start, t=0.0, total=t_end, labels=labels(start, a),
                                       alpha=a, **hdr).tobytes())
        drift = cam["run_drift_deg"]
        k_s = 1 - math.exp(-1 / (fps * float(cam["follow_smooth_s"])))
        lk, ld = np.array(rv[0], float), math.log(rv[1])
        for k in range(n_run):                         # 4. the run
            t = min(k * speed / fps, t_end)
            cars = to_c(state_at(steps, t))
            c_t, d_t = fit(cars)                       # camera eases toward the box + cars still driving
            lk, ld = lk + (c_t - lk) * k_s, ld + (math.log(d_t) - ld) * k_s
            film.set_cam(lk, math.exp(ld), rv[2] + drift * (k / max(n_run - 1, 1)), rv[3])
            img = film.frame(cars, geo, 1.0, inset=True)
            last = (img, cars)
            w.stdin.write(draw_overlay(img, ink, film, cars=cars, t=t, total=t_end, labels=labels(cars, 1), **hdr).tobytes())
            n_frames += 1
            if k % (fps * 10) == 0:
                print(f"  {name}: {t:5.1f} / {t_end:.1f} s sim, {time.time() - t_wall:5.0f} s wall", flush=True)
        met = res["metrics"]
        gap = met.get("min_gap") or met.get("min_h")
        lines = ["finish order:   " + "   ".join(f"{n}. {car_name(i)}" for n, i in enumerate(res["order"], 1)),
                 f"robot finished at {res['finish_s'].get('0', '–')} s   ·   all cars done at {t_end:.1f} s"
                 + (f"   ·   min safety margin {gap:.2f} m" if isinstance(gap, (int, float)) and gap < 1e3 else ""),
                 f"variant {rcfg['variant']} (lease lock + CBF + latency margin) · measured Nov 8 Wi-Fi delays"]
        card = {"pass": res["pass"], "title": sc["title"], "checks": res["checks"], "lines": lines}
        img, cars = last
        for k in range(n_out):                         # 5. result card
            a = min(1.0, k / (0.5 * fps))
            w.stdin.write(draw_overlay(img, ink, film, cars=cars, t=t_end, total=t_end, card=card, alpha=1.0,
                                       labels=labels(cars, 1), **hdr).tobytes() if a >= 1 else
                          draw_overlay(img, ink, film, card=card, alpha=a).tobytes())
    finally:
        if writer is None:
            w.stdin.close()
            w.wait()
    from PIL import Image
    Image.fromarray(draw_overlay(last[0], ink, film, cars=last[1], t=t_end, total=t_end,
                                 labels=labels(last[1], 1), **hdr)).save(out_dir / f"{idx:02d}_{name}.png")
    dur = (n_card + n_ov + n_zoom + n_hold + n_run + n_out) / fps
    print(f"  wrote {path.name}: {dur:.1f} s of video, {'PASS' if res['pass'] else 'FAIL'}, "
          f"{time.time() - t_wall:.0f} s to render", flush=True)
    return {"file": path.name, "scenario": name, "title": sc["title"], "site": sc["site"], "pass": res["pass"],
            "speed": speed, "video_s": round(dur, 1), "sim_s": round(t_end, 1),
            "run_starts_at_s": round((n_card + n_ov + n_zoom + n_hold) / fps, 1), "order": res["order"],
            "finish_s": res["finish_s"], "checks": res["checks"]}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", nargs="*", help="scenario names (default: all in render_video.yaml)")
    ap.add_argument("--quick", action="store_true", help="960x540 and twice the speed: a fast preview")
    ap.add_argument("--out", help="output folder (default: out_dir in render_video.yaml / <timestamp>)")
    ap.add_argument("--reel", action="store_true", help="one short video of every scenario (settings: reel)")
    args = ap.parse_args()
    rcfg = yaml.safe_load(open(HERE / "render_video.yaml"))
    if args.reel:
        rcfg.update({k: v for k, v in rcfg["reel"].items() if k != "intro"})
    dcfg = yaml.safe_load(open(HERE / "twin_dashboard.yaml"))
    if not shutil.which("ffmpeg"):
        sys.exit("ffmpeg not found (Mac: brew install ffmpeg)")
    repo = find_repo()
    W, H = (960, 540) if args.quick else (int(rcfg["width"]), int(rcfg["height"]))
    scs = [s for s in rcfg["scenarios"] if not args.only or s["name"] in args.only]
    if not scs:
        sys.exit(f"no such scenario; choose from {[s['name'] for s in rcfg['scenarios']]}")
    if args.out:
        out_dir = Path(args.out)
    else:      # same rule as the dashboard's logs: inside a CSCI-513 checkout -> its jetauto_recordings/
        root = Path(rcfg["out_dir"])
        if not root.is_absolute():
            root = (TOOLKIT.parent / root.relative_to("CSCI-513") if (TOOLKIT.parent / "coord_core").is_dir()
                    and root.parts[0] == "CSCI-513" else TOOLKIT / root)
        out_dir = root / datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f"Rendering {len(scs)} scenario video(s) at {W}x{H} into {out_dir}", flush=True)
    film = Film(dcfg, rcfg, W, H)
    ink = Ink(rcfg["style"]["font"], W, H)
    done = []
    reel = None
    if args.reel:
        ext = "mov" if rcfg["codec"] == "prores" else "mp4"
        reel = open_writer(out_dir / f"simulation_reel.{ext}", W, H, int(rcfg["fps"]), rcfg)
        intro = rcfg["reel"]["intro"]
        write_card(reel, card_image(W, H, [tuple(r) for r in intro["lines"]], rcfg["cards"]["font"]),
                   float(intro["seconds"]), int(rcfg["fps"]))
    t0 = float(rcfg["reel"]["intro"]["seconds"]) if args.reel else 0.0
    for i, sc in enumerate(scs, 1):
        print(f"[{i}/{len(scs)}] {sc['name']} at {sc['site']}", flush=True)
        v = render_one(film, ink, repo, dcfg, rcfg, sc, i, len(scs), out_dir, args.quick, writer=reel)
        if reel:
            v["file"], v["starts_at_s"] = reel.args[-1].split("/")[-1], round(t0, 1)
            t0 += v["video_s"]
        done.append(v)
        (out_dir / "videos.json").write_text(json.dumps(done, indent=2))
    if reel:
        reel.stdin.close()
        reel.wait()
        print(f"  reel: {t0:.1f} s", flush=True)
    with open(out_dir / "README.md", "w") as f:
        f.write("# Scenario videos\n\nUSC campus twin (1:10), team coordination stack, variant "
                f"`{rcfg['variant']}`, seed {rcfg['seed']}. Each clip: campus overview → zoom to the site → "
                "run → result card. `run starts` = where the cars start moving (a good cut point).\n\n"
                "| Clip | Scenario | Site | Result | Length | Run starts | Speed |\n|---|---|---|---|---|---|---|\n")
        if reel:
            f.write(f"\nOne video, `simulation_reel`, {t0:.1f} s; each scenario starts at:\n\n")
            for v in done:
                f.write(f"- {v['starts_at_s']:.1f} s: {v['title']} ({v['scenario']}, {v['speed']:g}x)\n")
            f.write("\n")
        for v in done:
            f.write(f"| {v['file']} | {v['title']} | {v['site']} | {'PASS' if v['pass'] else 'FAIL'} | "
                    f"{v['video_s']} s | {v['run_starts_at_s']} s | {v['speed']:g}× |\n")
    print(f"Done: {out_dir}", flush=True)


if __name__ == "__main__":
    main()
