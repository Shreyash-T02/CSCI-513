"""Display-only cameras, annotations and controller status for campus demos.

All geometry here belongs to MjvScene, never MjModel. Reading evaluator state for
the dashboard does not expose it to an Agent or change a command/physics step.
"""
from __future__ import annotations

import math
from functools import lru_cache
from queue import SimpleQueue

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from . import CAMERAS, robot_visuals

COLORS = ((.12, .65, 1., 1.), (1., .67, .12, 1.), (.18, .85, .54, 1.))
BACKGROUND = (18, 25, 35)
TEXT = (225, 232, 241)
MUTED = (156, 173, 192)


@lru_cache(maxsize=8)
def font(size):
    try:
        return ImageFont.truetype('DejaVuSans.ttf', size)
    except OSError:
        return ImageFont.load_default(size=size)


def camera_for(model, world=None, mode='demo', aspect=1.5):
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(camera)
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.azimuth, camera.elevation = 90., -89.
    camera.lookat[:] = model.stat.center
    camera.distance = model.stat.extent * 2.3
    if mode == 'campus':
        camera.lookat[:] = [0., 0., 0.]
        from .map_profiles import model_scale
        camera.distance = 1800. * model_scale(model)
    elif mode == 'context' and world is not None:
        camera.lookat[:] = world.extra['map_site']['center']
        camera.distance = world.extra['map_site']['extent'] * 2.3
        camera.azimuth, camera.elevation = 62., -80.
    elif mode.startswith('follow') and world is not None:
        cid = int(mode[-1])
        camera.lookat[:] = [*world.data.qpos[world.qpos[cid]][:2], .2]
        camera.distance = 9.
    elif mode == 'demo' and world is not None:
        points = np.vstack([p.points for p in world.scenario.paths.values()])
        lower, upper = points.min(axis=0), points.max(axis=0)
        camera.lookat[:] = [*((lower + upper) / 2), .15]
        span = max((upper[0]-lower[0]+3.)/max(aspect, .5), upper[1]-lower[1]+3., 7.)
        camera.distance = span / (2*math.tan(math.radians(model.vis.global_.fovy)/2)) * 1.12
    return camera


def apply_camera(target, source):
    target.type = source.type
    target.lookat[:] = source.lookat
    target.distance, target.azimuth, target.elevation = source.distance, source.azimuth, source.elevation


def status_rows(world):
    """Use actual last-tick diagnostics; before the first tick report no sample."""
    rows = []
    for cid in world.runners:
        diag = world.diags.get(cid, {})
        regions = diag.get('lock', {}).get('regions', {})
        lock = ', '.join(str(r['state']) for r in regions.values()) if regions else (
            'NO SHARED REGION' if not world.scenario.regions else 'NOT SAMPLED')
        velocity = world.data.qvel[world.qvel[cid]][:2]
        rows.append({'car_id': cid, 'speed': float(np.linalg.norm(velocity)),
                     'command_speed': world.commands[cid].speed,
                     'lock': lock, 'cbf': diag.get('cbf', 'NOT SAMPLED'),
                     'finished': cid in world.finished_at})
    return rows


def dashboard(world, *, width=360, height=720, summary=None, camera='demo', paused=False,
              annotations=True, cloud=True, faded=True):
    image = Image.new('RGB', (width, height), BACKGROUND)
    draw = ImageDraw.Draw(image)
    small, normal, heading = font(12), font(14), font(19)
    title = 'USC CAMPUS | MAP 1:10' if world.map_profile == 'scaled' else 'USC CAMPUS DEMONSTRATION'
    draw.text((18, 16), title, font=heading, fill=TEXT)
    draw.text((18, 47), f'{world.scenario.name}  |  {world.params.cbf.backend}', font=normal, fill=TEXT)
    draw.text((18, 70), f't = {world.data.time:6.2f} s    ALL CARS SIMULATED', font=normal, fill=MUTED)
    if summary is None:
        phase, color = ('PAUSED', (255, 208, 100)) if paused else ('RUNNING', (108, 206, 247))
        if not paused and not world.diags:
            phase = 'READY'
    else:
        phase, color = ('PASS', (106, 222, 161)) if summary['pass'] else ('FAIL / INCOMPLETE', (255, 136, 121))
    draw.rounded_rectangle((16, 100, width-16, 132), radius=5, fill=(34, 47, 62))
    draw.text((27, 106), phase, font=normal, fill=color)
    for index, row in enumerate(status_rows(world)):
        y = 145 + index*98
        color = tuple(int(v*255) for v in COLORS[row['car_id']][:3])
        draw.rounded_rectangle((16, y, width-16, y+89), radius=6, fill=(28, 38, 51))
        draw.rectangle((16, y+7, 20, y+82), fill=color)
        robot = robot_visuals.robot(world.robots[row['car_id']])['label']
        label = f'CAR {row["car_id"]}  {robot}' + ('  |  DONE' if row['finished'] else '')
        draw.text((29, y+7), label, font=normal, fill=color)
        draw.text((29, y+29), f'Actual {row["speed"]:.3f} m/s   Command {row["command_speed"]:.3f}', font=small, fill=TEXT)
        draw.text((29, y+48), 'Lock: '+row['lock'], font=small, fill=TEXT)
        cbf_color = (255, 136, 121) if row['cbf'] in ('INFEASIBLE_FALLBACK', 'STALE_ODOMETRY') else (
            (255, 208, 100) if row['cbf'] == 'ACTIVE' else MUTED)
        draw.text((29, y+66), 'CBF: '+row['cbf'], font=small, fill=cbf_color)
    y = 450
    gap = f'{world.min_body_gap:.3f} m' if math.isfinite(world.min_body_gap) else 'not sampled'
    draw.text((18, y), 'EVALUATOR (not controller input)', font=small, fill=MUTED)
    draw.text((18, y+20), f'Min body gap so far: {gap}', font=normal, fill=TEXT)
    draw.text((18, y+42), f'Required gap: {world.params.cbf.d_min:.3f} m', font=small, fill=MUTED)
    violations = []
    if world.counters['clearance_violation_episodes']:
        violations.append('CLEARANCE')
    if world.counters['physical_contact_steps']:
        violations.append('CONTACT')
    if world._mutex_s > 0:
        violations.append('REGION OVERLAP')
    if world.surface_violation_steps:
        violations.append('OFF MAPPED SURFACE')
    draw.text((18, y+62), ' / '.join(violations) if violations else 'No physical gate violations recorded',
              font=small, fill=(255, 136, 121) if violations else MUTED)
    event = world.extra.get('event', {})
    if event.get('type') == 'hard_brake':
        state = 'ISSUED' if world._brake_speed is not None else f'at {event["at_s"]:.1f}s'
        draw.text((18, y+82), f'Leader hard-stop command: {state}', font=small, fill=TEXT)
    elif summary is not None and not summary['objective_pass']:
        draw.text((18, y+82), 'Objective not completed before run ended.', font=small, fill=TEXT)
    draw.text((18, 555), f'Camera: {camera}   Seed: {world.seed}', font=small, fill=MUTED)
    draw.text((18, 576), f'Delay: {world.delay}', font=small, fill=MUTED)
    draw.text((18, 596), f'Loss: {world.loss}', font=small, fill=MUTED)
    draw.text((18, 620), 'F6 views   F7 follow car   Space pause', font=small, fill=TEXT)
    draw.text((18, 640), 'F8 annotations   F9 cloud   F10 panel', font=small, fill=TEXT)
    draw.text((18, 664), 'Labels/routes are display overlays only.', font=small, fill=MUTED)
    draw.text((18, 683), 'Canopies hidden; collisions unchanged.' if faded else 'Solid scenery; collisions unchanged.', font=small, fill=MUTED)
    if world.scenario.regions:
        draw.text((18, 701), 'Cyan = shared region; red = stop lines.', font=small, fill=MUTED)
    return image


class Presentation:
    def __init__(self, world, *, camera='demo', annotations=True, show_hud=True, solid_scenery=False):
        self.world = world
        self.camera = camera
        self.annotations = annotations
        self.show_hud = show_hud
        self.solid_scenery = solid_scenery
        self.show_cloud = world.pointcloud
        self.paused = False
        self.events = SimpleQueue()
        self._camera_changed = True
        self._viewport_size = None
        self._canopies = set()
        self._cloud = set()
        for gid in range(world.model.ngeom):
            geom = world.model.geom(gid)
            body = world.model.body(int(world.model.geom_bodyid[gid])).name
            if body.startswith('tree_') and world.model.geom_group[gid] in (2, 5):
                self._canopies.add(gid)
            if geom.name.startswith('pc_h'):
                self._cloud.add(gid)

    def key_callback(self, key):
        # Called on the GUI thread: queue intent, never touch model/data here.
        self.events.put(key)

    def process_events(self):
        while not self.events.empty():
            key = self.events.get()
            if key == 295:  # GLFW F6
                views = ('demo', 'context', 'free')
                self.camera = views[(views.index(self.camera)+1) % len(views)] if self.camera in views else 'demo'
                self._camera_changed = True
            elif key == 296:  # F7
                cid = (int(self.camera[-1])+1) % 3 if self.camera.startswith('follow') else 0
                self.camera = f'follow{cid}'
                self._camera_changed = True
            elif key == 297:
                self.annotations = not self.annotations
            elif key == 298:
                self.show_cloud = not self.show_cloud if self._cloud else False
            elif key == 299:
                self.show_hud = not self.show_hud
                self._camera_changed = True
            elif key == 32:
                self.paused = not self.paused

    def configure(self, camera, options, aspect=1.5):
        if self.camera != 'free' and (self._camera_changed or self.camera.startswith('follow')):
            apply_camera(camera, camera_for(self.world.model, self.world, self.camera, aspect))
        self._camera_changed = False
        options.geomgroup[3] = 0
        options.geomgroup[4] = 1
        options.geomgroup[1] = int(self.show_cloud)
        options.geomgroup[5] = int(self.solid_scenery)

    def decorate(self, scene):
        """Change render-scene copies only; model assets/collision data stay intact."""
        for index in range(scene.ngeom):
            geom = scene.geoms[index]
            if geom.objtype == mujoco.mjtObj.mjOBJ_GEOM:
                if geom.objid in self._canopies and not self.solid_scenery:
                    geom.rgba[3] = .16
                if geom.objid in self._cloud:
                    geom.rgba[3] = .22
        self.add_annotations(scene)

    def add_annotations(self, scene):
        if not self.annotations:
            return
        for rid, (x0, y0, x1, y1) in self.world.scenario.boxes.items():
            self._label(scene, [(x0+x1)/2, y1+.65, .1], f'SHARED REGION {rid}', (.4, .8, 1., 1.))
        for pid, path in self.world.scenario.paths.items():
            color = COLORS[pid % len(COLORS)]
            z = .055 + .012*pid
            for a, b in zip(path.points[:-1], path.points[1:]):
                self._connector(scene, mujoco.mjtGeom.mjGEOM_CAPSULE, [*a, z], [*b, z], .035, color)
            for s in np.arange(1.+pid*.6, path.length-.5, 3.):
                a, b = path.pos(s), path.pos(min(s+.45, path.length))
                self._connector(scene, mujoco.mjtGeom.mjGEOM_ARROW, [*a, z+.04], [*b, z+.04], .09, color)
        for spec in self.world.scenario.cars:
            cid = spec.id
            color = COLORS[cid]
            point = self.world.data.qpos[self.world.qpos[cid]][:2]
            self._connector(scene, mujoco.mjtGeom.mjGEOM_CAPSULE, [*point, .25], [*point, .65], .012, color)
            self._geom(scene, mujoco.mjtGeom.mjGEOM_SPHERE, [.07, 0, 0], [*point, .65], color)
            self._label(scene, [*point, .95], f'CAR {cid}', color)
            path = self.world.scenario.paths[spec.path]
            goal = np.asarray(path.pos(path.length))
            yaw = path.heading(path.length)
            tag = goal + .6*np.array([-math.sin(yaw), math.cos(yaw)])
            self._connector(scene, mujoco.mjtGeom.mjGEOM_CAPSULE, [*goal, .07], [*tag, .07], .012, color)
            self._label(scene, [*tag, .1], f'GOAL {cid}', color)

    @staticmethod
    def _geom(scene, kind, size, position, color):
        if scene.ngeom >= scene.maxgeom:
            raise RuntimeError('Presentation scene geometry capacity exceeded')
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(geom, kind, np.asarray(size, dtype=float), np.asarray(position, dtype=float),
                           np.eye(3).ravel(), np.asarray(color, dtype=np.float32))
        geom.emission = .5
        scene.ngeom += 1
        return geom

    @classmethod
    def _connector(cls, scene, kind, a, b, width, color):
        geom = cls._geom(scene, kind, [0, 0, 0], a, color)
        mujoco.mjv_connector(geom, kind, width, np.asarray(a, dtype=float), np.asarray(b, dtype=float))

    @classmethod
    def _label(cls, scene, point, text, color):
        geom = cls._geom(scene, mujoco.mjtGeom.mjGEOM_LABEL, [0, 0, 0], point, color)
        geom.label = text

    def update_viewer(self, viewer, summary=None):
        self.process_events()
        viewport = viewer.viewport
        if viewport is None:
            return
        width, height = int(viewport.width), int(viewport.height)
        if (width, height) != self._viewport_size:
            self._camera_changed = True
            self._viewport_size = (width, height)
        scale = min(1., width/1080, height/720) if self.show_hud and width >= 700 else 0.
        panel_width, panel_height = int(360*scale), int(720*scale)
        aspect = max(width-panel_width, 320)/max(height, 1)
        with viewer.lock():
            fitting = self._camera_changed or self.camera.startswith('follow')
            self.configure(viewer.cam, viewer.opt, aspect)
            if fitting and panel_width and self.camera != 'free':
                view_height = 2*viewer.cam.distance*math.tan(math.radians(self.world.model.vis.global_.fovy)/2)
                viewer.cam.lookat[0] += .5*panel_width/max(height, 1)*view_height
            viewer.user_scn.ngeom = 0
            self.add_annotations(viewer.user_scn)
        if panel_width:
            panel = dashboard(self.world, width=360, height=720, summary=summary,
                              camera=self.camera, paused=self.paused, faded=not self.solid_scenery)
            if panel.size != (panel_width, panel_height):
                panel = panel.resize((panel_width, panel_height))
            array = np.asarray(panel)
            viewer.set_images((mujoco.MjrRect(viewport.left+width-array.shape[1], viewport.bottom+height-array.shape[0],
                                            array.shape[1], array.shape[0]), array))
        else:
            viewer.clear_images()


def save_demo_frame(world, output, *, summary=None, camera='demo', annotations=True,
                    show_hud=True, solid_scenery=False):
    presenter = Presentation(world, camera=camera, annotations=annotations,
                             show_hud=show_hud, solid_scenery=solid_scenery)
    view = camera_for(world.model, world, camera, aspect=1040/720)
    options = mujoco.MjvOption()
    presenter.configure(view, options, aspect=1040/720)
    with mujoco.Renderer(world.model, height=720, width=1040,
                         max_geom=max(22000, world.model.ngeom*2)) as renderer:
        renderer.update_scene(world.data, camera=view, scene_option=options)
        presenter.decorate(renderer.scene)
        frame = Image.fromarray(renderer.render())
    if show_hud:
        canvas = Image.new('RGB', (1400, 720), BACKGROUND)
        canvas.paste(frame, (0, 0))
        canvas.paste(dashboard(world, summary=summary, camera=camera, faded=not solid_scenery), (1040, 0))
    else:
        canvas = frame
    draw = ImageDraw.Draw(canvas)
    draw.rectangle((0, 0, 1040, 43), fill=BACKGROUND)
    draw.text((16, 12), world.extra['map_site']['label'], font=font(16), fill=TEXT)
    output.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(output)
