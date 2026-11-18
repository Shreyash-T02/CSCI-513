"""Helper for jetauto.xml: body-frame cmd_vel, mecanum wheel animation, 2D lidar scan, depth-camera render.

    python jetauto_sim.py      # demo: the car drives and turns away from obstacles (for keyboard driving use drive_usc.py)

Multiple robots: attach jetauto.xml several times with a prefix (e.g. mjSpec.attach(..., prefix="r1_"))
and create JetAuto(model, data, prefix="r1_") for each one.
"""
import numpy as np
import mujoco

WHEEL_R = 0.049               # m, jetauto_car.urdf.xacro
LX, LY = 0.097397, 0.086125   # wheel offsets from base center (m)
LIDAR_MIN, LIDAR_MAX = 0.15, 12.0   # RPLIDAR A1 / Hiwonder Gazebo config
VISUAL_GROUP = 2              # visual-only meshes; the lidar ignores them like Gazebo does


class JetAuto:
    def __init__(self, model, data, prefix="", n_beams=360):
        self.m, self.d, self.p = model, data, prefix
        a = lambda n: model.actuator(prefix + n).id
        self.act_base = [a("vx"), a("vy"), a("wz")]
        self.act_wheel = [a("wheel_fl"), a("wheel_fr"), a("wheel_rl"), a("wheel_rr")]
        self.act_cam = a("camera_pan")
        self.xy_adr = model.jnt_qposadr[model.joint(prefix + "base_x").id]
        self.yaw_adr = model.jnt_qposadr[model.joint(prefix + "base_yaw").id]
        self.lidar_site = model.site(prefix + "lidar_sim_frame").id
        self.foot_site = model.site(prefix + "base_footprint").id

        # every geom belonging to this robot (lidar should not see its own chassis)
        root = model.body(prefix + "jetauto").id
        bodies = {b for b in range(model.nbody) if self._is_desc(b, root)}
        self.own_geoms = np.array([g for g in range(model.ngeom) if model.geom_bodyid[g] in bodies])
        self._own_set = set(self.own_geoms.tolist())
        self.base_body = model.body(prefix + "base_link").id

        self.n_beams = n_beams
        self.beam_angles = np.linspace(0, 2 * np.pi, n_beams, endpoint=False)  # 0 = robot +x, CCW
        self._geomgroup = np.ones(6, np.uint8)
        self._geomgroup[VISUAL_GROUP] = 0
        self._renderer = None

    def _is_desc(self, b, root):
        while b != 0:
            if b == root:
                return True
            b = self.m.body_parentid[b]
        return False

    # ---------------------------------------------------------------- state / control
    @property
    def pose(self):
        """(x, y, yaw) in the world frame."""
        p = self.d.site_xpos[self.foot_site]
        R = self.d.site_xmat[self.foot_site].reshape(3, 3)
        return float(p[0]), float(p[1]), float(np.arctan2(R[1, 0], R[0, 0]))

    def cmd_vel(self, vx, vy, wz):
        """Body-frame velocity command (m/s, m/s, rad/s), same convention as ROS cmd_vel on the real robot.
        Call every control step (the base is rotated, so the world-frame command changes with yaw)."""
        th = self.d.qpos[self.yaw_adr]  # yaw relative to the spawn frame (slide axes live in that frame)
        c, s = np.cos(th), np.sin(th)
        self.d.ctrl[self.act_base] = [c * vx - s * vy, s * vx + c * vy, wz]
        k = LX + LY
        self.d.ctrl[self.act_wheel] = np.array([vx - vy - k * wz,   # front-left
                                                vx + vy + k * wz,   # front-right
                                                vx + vy - k * wz,   # rear-left
                                                vx - vy + k * wz]) / WHEEL_R  # rear-right

    def pan_camera(self, angle):
        self.d.ctrl[self.act_cam] = angle

    # ---------------------------------------------------------------- sensors
    def scan(self):
        """2D lidar ranges (m), one per beam_angles entry; np.inf = nothing in [0.15, 12] m."""
        n = self.n_beams
        if not self.d.site_xmat[self.lidar_site].any():   # called before the first mj_step/mj_forward
            mujoco.mj_kinematics(self.m, self.d)
        pos = self.d.site_xpos[self.lidar_site].copy()
        R = self.d.site_xmat[self.lidar_site].reshape(3, 3)
        dirs = (R @ np.stack([np.cos(self.beam_angles), np.sin(self.beam_angles), np.zeros(n)])).T.copy()
        total = np.zeros(n)
        result = np.full(n, np.inf)
        # pass 1: all beams at once, skipping the chassis body that encloses the lidar
        gid = np.zeros(n, np.int32)
        dist = np.zeros(n)
        mujoco.mj_multiRay(self.m, self.d, pos, dirs.ravel(), self._geomgroup, 1, self.base_body, gid, dist, None, n,
                           LIDAR_MAX + 1.0)
        hit = gid >= 0
        own = hit & np.isin(gid, self.own_geoms)
        result[hit & ~own] = dist[hit & ~own]
        todo = np.where(own)[0]
        step = dist[todo] + 1e-4
        origins = pos[None] + dirs[todo] * step[:, None]
        total[todo] = step
        # pass 2: the few beams that hit another part of this robot (screen, camera): restart past it
        for _ in range(5):
            if len(todo) == 0:
                break
            keep = []
            for idx, r in enumerate(todo):
                g = np.zeros(1, np.int32)
                dd = mujoco.mj_ray(self.m, self.d, origins[idx], dirs[r], self._geomgroup, 1, self.base_body, g)
                if g[0] < 0:
                    continue
                if g[0] in self._own_set:
                    origins[idx] = origins[idx] + dirs[r] * (dd + 1e-4)
                    total[r] += dd + 1e-4
                    keep.append(idx)
                else:
                    result[r] = total[r] + dd
            todo, origins = todo[keep], origins[keep]
        result[(result < LIDAR_MIN) | (result > LIDAR_MAX)] = np.inf
        return result

    def imu(self):
        s = lambda n: self.d.sensor(self.p + n).data.copy()
        return {"gyro": s("imu_gyro"), "accel": s("imu_accel"), "quat": s("imu_quat")}

    def camera(self, depth=False, width=640, height=480):
        """RGB (uint8 HxWx3) or depth (float32 metres) image from the depth camera."""
        if self._renderer is None or (self._renderer.width, self._renderer.height) != (width, height):
            self._renderer = mujoco.Renderer(self.m, height, width)
        r = self._renderer
        r.enable_depth_rendering() if depth else r.disable_depth_rendering()
        r.update_scene(self.d, camera=self.p + "depth_camera")
        return r.render()


if __name__ == "__main__":
    import mujoco.viewer
    import sys
    scene = sys.argv[1] if len(sys.argv) > 1 else "usc_drive.xml"
    m = mujoco.MjModel.from_xml_path(scene)
    d = mujoco.MjData(m)
    bot = JetAuto(m, d, prefix=sys.argv[2] if len(sys.argv) > 2 else "car0_", n_beams=180)
    front = np.abs(np.angle(np.exp(1j * bot.beam_angles))) < np.radians(25)
    with mujoco.viewer.launch_passive(m, d) as v:
        step = 0
        while v.is_running():
            if step % 50 == 0:  # 10 Hz scan
                blocked = bot.scan()[front].min() < 0.4
            bot.cmd_vel(0.0 if blocked else 0.25, 0.0, 0.8 if blocked else 0.0)
            mujoco.mj_step(m, d)
            v.sync()
            step += 1
