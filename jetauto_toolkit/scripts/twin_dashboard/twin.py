"""The MuJoCo digital twin: the team's 1:10 USC campus with the JetAuto (twin_assets/, copied from
origin/shreyash-dev by fetch_twin_assets.sh; the XML is used as is).

jetauto.xml drives the base with three velocity actuators on planar joints (x, y, yaw), so
mecanum sideways motion is modelled. What it does not model is the real robot's delay and
acceleration limit; `CommandModel` adds those in front of the actuators (twin section of the yaml).

Nothing is rendered here: the page draws the scene with three.js from `scene_export()` (the
compiled model's own geoms and mesh vertices) and moves the robot with `poses()`.
"""
from __future__ import annotations

import collections
import json
import math
import struct
from pathlib import Path

import numpy as np

from geometry import body_to_world, compose, inverse, wrap

try:
    import mujoco
except ImportError:          # physics: false, or a machine without the wheel
    mujoco = None


class CommandModel:
    """Body-frame (vx, vy, wz) request -> what the robot actually does: dead time, then
    acceleration-limited ramps (measured on the real robot, Nov 3 / Nov 8)."""

    def __init__(self, cfg):
        self.c = cfg
        self.reset()

    def step(self, t: float, cmd, dt: float):
        self.queue.append((t, tuple(cmd)))
        while self.queue and t - self.queue[0][0] >= self.c["dead_time_s"]:
            self.target = self.queue.popleft()[1]          # the command that acts now
        speeding_up = lambda i: abs(self.target[i]) > abs(self.out[i])
        for i, lim in enumerate((self.c["accel"], self.c["accel"], self.c["yaw_accel"])):
            if i < 2 and not speeding_up(i):
                lim = self.c["decel"]
            self.out[i] += max(-lim * dt, min(lim * dt, self.target[i] - self.out[i]))
        return tuple(self.out)

    def reset(self):
        self.queue = collections.deque()
        self.target = (0.0, 0.0, 0.0)
        self.out = [0.0, 0.0, 0.0]


class Twin:
    def __init__(self, cfg, toolkit: Path):
        self.c = cfg
        self.dir = toolkit / cfg["assets_dir"]
        self.scene_path = self.dir / cfg["scene"]
        if mujoco is None:
            raise RuntimeError("python package 'mujoco' is not installed (pip install mujoco)")
        if not self.scene_path.exists():
            raise RuntimeError(f"{self.scene_path} missing: run scripts/twin_dashboard/fetch_twin_assets.sh")
        self.m = mujoco.MjModel.from_xml_path(str(self.scene_path))
        self.m.opt.timestep = float(cfg["timestep"])
        if not cfg["contacts"]:
            self.m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
        self.d = mujoco.MjData(self.m)
        p = cfg["robot_prefix"]
        self.root = self.m.body(p + "jetauto").id
        j = lambda n: self.m.jnt_qposadr[self.m.joint(p + n).id]
        self.qx, self.qy, self.qyaw = j("base_x"), j("base_y"), j("base_yaw")
        self.dx, self.dy, self.dyaw = (self.m.jnt_dofadr[self.m.joint(p + n).id] for n in ("base_x", "base_y", "base_yaw"))
        a = lambda n: self.m.actuator(p + n).id
        self.act = [a("vx"), a("vy"), a("wz")]
        self.wheels = [a("wheel_fl"), a("wheel_fr"), a("wheel_rl"), a("wheel_rr")]
        self.dyn_bodies = [b for b in range(self.m.nbody) if self._under(b, self.root)]
        mujoco.mj_forward(self.m, self.d)
        # The robot's planar joints live in the frame it was attached with (the spawn frame).
        self.spawn = self._body_pose(self.root)
        self.home = self.spawn
        self.cmdm = CommandModel(cfg)
        self.v_world = (0.0, 0.0, 0.0)
        self.t = 0.0

    def _under(self, b, root):
        while b > 0:
            if b == root:
                return True
            b = self.m.body_parentid[b]
        return False

    def _body_pose(self, b):
        x, y = self.d.xpos[b][0], self.d.xpos[b][1]
        w, qx, qy, qz = self.d.xquat[b]
        return (float(x), float(y), math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))

    # ---------------------------------------------------------------- pose
    def pose(self):
        """Robot pose in campus coordinates (scaled map metres)."""
        q = (float(self.d.qpos[self.qx]), float(self.d.qpos[self.qy]), float(self.d.qpos[self.qyaw]))
        return compose(self.spawn, q)

    def set_pose(self, pose) -> None:
        q = compose(inverse(self.spawn), pose)
        self.d.qpos[self.qx], self.d.qpos[self.qy], self.d.qpos[self.qyaw] = q
        self.d.qvel[self.dx] = self.d.qvel[self.dy] = self.d.qvel[self.dyaw] = 0.0
        self.cmdm.reset()
        mujoco.mj_forward(self.m, self.d)

    # ---------------------------------------------------------------- driving
    def drive(self, cmd, dt: float) -> None:
        """Advance the twin by dt seconds under a body-frame (vx, vy, wz) command."""
        self.t += dt
        vx, vy, wz = self.cmdm.step(self.t, cmd, dt)
        yaw = self.pose()[2]
        wx, wy = body_to_world(yaw, vx, vy)
        jx, jy = body_to_world(-self.spawn[2], wx, wy)      # world -> spawn (joint) frame
        self.d.ctrl[self.act[0]], self.d.ctrl[self.act[1]], self.d.ctrl[self.act[2]] = jx, jy, wz
        self.v_world = (wx, wy, wz)
        r, k = self.c["wheel_radius"], self.c["wheel_lx"] + self.c["wheel_ly"]
        # mecanum wheel speeds, same formula as jetauto_sim.py (wheels are drawn only)
        for a, w in zip(self.wheels, (vx - vy - k * wz, vx + vy + k * wz, vx + vy - k * wz, vx - vy + k * wz)):
            self.d.ctrl[a] = w / r
        n = max(1, int(round(dt / self.m.opt.timestep)))
        for _ in range(n):
            mujoco.mj_step(self.m, self.d)

    def scan(self, n=360, max_range=12.0, height=0.13, skip=0.22):
        """Virtual 2-D lidar of the twin robot against the campus (buildings, trees, signs):
        points in the robot frame (x ahead, y left). Used for the free-space check in twin tests.
        Each ray starts `skip` m out from the robot's centre, past its own collision shapes."""
        x, y, yaw = self.pose()
        group = np.array([1, 1, 0, 1, 1, 1], dtype=np.uint8)       # skip visual-only meshes (group 2)
        gid = np.zeros(1, dtype=np.int32)
        pts = []
        for a in np.linspace(0, 2 * np.pi, n, endpoint=False):
            c, s_ = math.cos(yaw + a), math.sin(yaw + a)
            pnt = np.array([x + skip * c, y + skip * s_, height])
            d = mujoco.mj_ray(self.m, self.d, pnt, np.array([c, s_, 0.0]), group, 1, self.root, gid)
            if 0 <= d < max_range - skip:
                r = d + skip
                pts.append((r * math.cos(a), r * math.sin(a)))
        return pts

    # ---------------------------------------------------------------- free space on the campus
    def occupied(self, xy):
        """For each (x, y): does anything stand at robot height there (building, trunk, sign, bush)?
        Uses a 2-D occupancy grid (twin.occ_res) rasterised from the model's own static geoms: every
        geom reaching between occ_floor_m and occ_top_m adds its footprint. Built per occ_chunk_m chunk."""
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        res, size = self.c["occ_res"], self.c["occ_chunk_m"]
        n = int(round(size / res))
        ci = np.floor(xy / size).astype(int)
        out = np.zeros(len(xy), dtype=bool)
        for key in {tuple(k) for k in ci}:
            grid = self._chunk(key, n, res, size)
            sel = (ci[:, 0] == key[0]) & (ci[:, 1] == key[1])
            local = np.clip(((xy[sel] - np.array(key) * size) / res).astype(int), 0, n - 1)
            out[sel] = grid[local[:, 0], local[:, 1]]
        return out

    def _footprints(self):
        """(bbox, kind, data) for each static geom that blocks the robot: polygons (meshes, boxes)
        and circles (cylinders, spheres, ellipsoids)."""
        if hasattr(self, "_fp"):
            return self._fp
        m, d = self.m, self.d
        top, floor = self.c["occ_top_m"], self.c["occ_floor_m"]
        fps = []
        for g in range(m.ngeom):
            t, b = int(m.geom_type[g]), int(m.geom_bodyid[g])
            if m.geom_group[g] == 2 or t == 0 or self._under(b, self.root):
                continue
            pos, R, size = d.geom_xpos[g], d.geom_xmat[g].reshape(3, 3), m.geom_size[g]
            if t == 7:                                   # mesh: footprint = convex hull of its vertices
                va, vn = int(m.mesh_vertadr[m.geom_dataid[g]]), int(m.mesh_vertnum[m.geom_dataid[g]])
                w = m.mesh_vert[va:va + vn] @ R.T + pos
                if w[:, 2].max() < floor or w[:, 2].min() > top:
                    continue
                poly = _hull(w[:, :2])
                fps.append((np.r_[poly.min(0), poly.max(0)], "poly", poly))
            elif t == 6:                                 # box
                if pos[2] + size[2] < floor or pos[2] - size[2] > top:
                    continue
                c = np.array([[sx * size[0], sy * size[1], 0] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
                poly = (c @ R.T + pos)[:, :2]
                fps.append((np.r_[poly.min(0), poly.max(0)], "poly", poly))
            elif t in (2, 3, 4, 5):                      # sphere, capsule, ellipsoid, cylinder
                hz = {2: size[0], 3: size[1] + size[0], 4: size[2], 5: size[1]}[t]
                if pos[2] + hz < floor or pos[2] - hz > top:
                    continue
                r = float(max(size[0], size[1] if t == 4 else size[0]))
                fps.append((np.r_[pos[:2] - r, pos[:2] + r], "circle", (pos[:2].copy(), r)))
        self._fp = fps
        return fps

    def _chunk(self, key, n, res, size):
        if not hasattr(self, "_occ"):
            self._occ = {}
        if key in self._occ:
            return self._occ[key]
        x0, y0 = key[0] * size, key[1] * size
        grid = np.zeros((n, n), dtype=bool)
        cx = x0 + (np.arange(n) + 0.5) * res
        cy = y0 + (np.arange(n) + 0.5) * res
        for bb, kind, data in self._footprints():
            if bb[2] < x0 or bb[0] > x0 + size or bb[3] < y0 or bb[1] > y0 + size:
                continue
            i0, i1 = np.searchsorted(cx, bb[0]), np.searchsorted(cx, bb[2], "right")
            j0, j1 = np.searchsorted(cy, bb[1]), np.searchsorted(cy, bb[3], "right")
            if i0 >= i1 or j0 >= j1:
                continue
            X, Y = np.meshgrid(cx[i0:i1], cy[j0:j1], indexing="ij")
            if kind == "circle":
                (px, py), r = data
                inside = (X - px) ** 2 + (Y - py) ** 2 <= r * r
            else:
                inside = _in_convex(data, X, Y)
            grid[i0:i1, j0:j1] |= inside
        self._occ[key] = grid
        return grid

    def collisions(self):
        """Names of world geoms the robot touches (contacts on)."""
        hits = set()
        for i in range(self.d.ncon):
            g1, g2 = self.d.contact[i].geom1, self.d.contact[i].geom2
            b1, b2 = self.m.geom_bodyid[g1], self.m.geom_bodyid[g2]
            for g, b, o in ((g1, b1, b2), (g2, b2, b1)):
                if self._under(o, self.root) and not self._under(b, self.root):
                    hits.add(self.m.geom(g).name or self.m.body(b).name or f"geom{g}")
        return sorted(hits)

    # ---------------------------------------------------------------- export to the page
    def poses(self):
        """Moving bodies only: [[x, y, z, qw, qx, qy, qz], ...] in dyn_bodies order."""
        return np.round(np.hstack([self.d.xpos[self.dyn_bodies], self.d.xquat[self.dyn_bodies]]), 4).tolist()

    def scene_export(self, cache: Path):
        """(json_bytes, bin_bytes): every visible geom and the mesh vertex/face arrays."""
        key = f"v2-{self.scene_path.stat().st_mtime_ns}-{self.c['visible_groups']}"
        jf, bf = cache / "scene.json", cache / "scene.bin"
        if jf.exists() and bf.exists():
            j = json.loads(jf.read_text())
            if j.get("key") == key:
                return jf.read_bytes(), bf.read_bytes()
        m, d = self.m, self.d
        vis = set(self.c["visible_groups"])
        dyn = {b: i for i, b in enumerate(self.dyn_bodies)}
        blobs, offset, meshes = [], 0, {}

        def add_mesh(mid):
            nonlocal offset
            if mid in meshes:
                return meshes[mid]
            va, vn = int(m.mesh_vertadr[mid]), int(m.mesh_vertnum[mid])
            fa, fn = int(m.mesh_faceadr[mid]), int(m.mesh_facenum[mid])
            v = m.mesh_vert[va:va + vn].astype("<f4").tobytes()
            f = m.mesh_face[fa:fa + fn].astype("<u4").tobytes()
            meshes[mid] = {"v": [offset, vn], "f": [offset + len(v), fn]}
            blobs.extend([v, f])
            offset += len(v) + len(f)
            return meshes[mid]

        geoms = []
        types = {0: "plane", 2: "sphere", 3: "capsule", 4: "ellipsoid", 5: "cylinder", 6: "box", 7: "mesh"}
        for g in range(m.ngeom):
            if m.geom_group[g] not in vis or int(m.geom_type[g]) not in types:
                continue
            mat = m.geom_matid[g]
            rgba = (m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]).tolist()
            if mat >= 0 and (np.asarray(m.mat_texid[mat]) >= 0).any():
                # textures are not sent: stop-sign faces become plain red, name plates are left out
                if "stop" not in (m.material(mat).name or ""):
                    continue
                rgba = [0.75, 0.08, 0.08, 1.0]
            if rgba[3] <= 0.01:
                continue
            b = int(m.geom_bodyid[g])
            moving = b in dyn
            pos = m.geom_pos[g] if moving else d.geom_xpos[g]
            if moving:
                quat = m.geom_quat[g]
            else:
                quat = np.zeros(4)
                mujoco.mju_mat2Quat(quat, d.geom_xmat[g])
            e = {"t": types[int(m.geom_type[g])], "s": np.round(m.geom_size[g], 4).tolist(),
                 "p": np.round(pos, 4).tolist(), "q": np.round(quat, 5).tolist(),
                 "c": [round(x, 3) for x in rgba]}
            if moving:
                e["b"] = dyn[b]
            if e["t"] == "mesh":
                e["m"] = add_mesh(int(m.geom_dataid[g]))
            geoms.append(e)
        info = {"key": key, "geoms": geoms, "bodies": len(self.dyn_bodies), "extent": float(m.stat.extent),
                "center": np.round(m.stat.center, 3).tolist(), "home": self.home,
                "scale": self._map_scale(), "source": (self.dir / "SOURCE_COMMIT").read_text().split()
                if (self.dir / "SOURCE_COMMIT").exists() else []}
        jb, bb = json.dumps(info, separators=(",", ":")).encode(), b"".join(blobs)
        cache.mkdir(parents=True, exist_ok=True)
        jf.write_bytes(jb)
        bf.write_bytes(bb)
        return jb, bb

    def _map_scale(self):
        try:
            i = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_NUMERIC, "map_scale")
            return float(self.m.numeric_data[self.m.numeric_adr[i]]) if i >= 0 else 1.0
        except Exception:
            return 1.0


def _hull(pts):
    """Convex hull (counter-clockwise) of 2-D points, monotone chain."""
    pts = sorted(set(map(tuple, np.round(pts, 4))))
    if len(pts) < 3:
        return np.array(pts)
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return np.array(lo[:-1] + hi[:-1])


def _in_convex(poly, X, Y):
    """Points (X, Y arrays) inside a counter-clockwise convex polygon."""
    inside = np.ones(X.shape, dtype=bool)
    for (ax, ay), (bx, by) in zip(poly, np.roll(poly, -1, axis=0)):
        inside &= (bx - ax) * (Y - ay) - (by - ay) * (X - ax) >= 0
    return inside
