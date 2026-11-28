"""Map viewer, point-cloud inspection, and decentralized campus experiments."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import time

from . import SCENES, SITE_IDS, CAMERAS

ROOT = Path(__file__).resolve().parents[2]


def finite(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite(v) for v in value]
    return value


def write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(finite(data), indent=2, allow_nan=False) + '\n')


def save_preview(model, data, output, title, *, overview=False, site=None):
    import mujoco
    from PIL import Image, ImageDraw
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(camera)
    camera.lookat[:] = model.stat.center
    camera.distance = model.stat.extent * 2.3
    camera.azimuth, camera.elevation = 62, -65
    if site is not None:
        camera.azimuth, camera.elevation = 90, -88
    options = mujoco.MjvOption()
    # Collision meshes remain physical but are hidden behind the building visuals.
    options.geomgroup[3] = 0
    options.geomgroup[4] = 1
    if overview:
        camera.lookat[:] = [0, 0, 0]
        from .map_profiles import model_scale
        camera.distance, camera.azimuth, camera.elevation = 1800 * model_scale(model), 90, -88
    with mujoco.Renderer(model, height=720, width=1000, max_geom=max(20000, model.ngeom * 2)) as renderer:
        renderer.update_scene(data, camera=camera, scene_option=options)
        picture = Image.fromarray(renderer.render())
    draw = ImageDraw.Draw(picture)
    draw.rectangle((0, 0, 1000, 42), fill=(17, 24, 33))
    draw.text((12, 13), title, fill='white')
    output.parent.mkdir(parents=True, exist_ok=True)
    picture.save(output)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('map', 'pointcloud', 'three_car', 'inspect', 'check_routes', 'sites', 'graphics'), default='three_car')
    parser.add_argument('--map', dest='map_profile', choices=('full', 'scaled'), default='full',
                        help='full campus or supplied 1:10 campus; robot size is unchanged')
    parser.add_argument('--scene', choices=SCENES, default='intersection')
    parser.add_argument('--site', choices=SITE_IDS, default='intersection', help='existing map location for --mode sites')
    parser.add_argument('--backend', choices=('legacy', 'lane_qp'), default='legacy')
    parser.add_argument('--pointcloud', action='store_true', help='include the visual overlay with three cars')
    parser.add_argument('--robot-model', choices=('shaili', 'primitive'), default='shaili',
                        help='shaili = URDF meshes for each car; primitive = footprint cylinders')
    import yaml
    fleets = tuple(yaml.safe_load((ROOT / 'config/robots.yaml').read_text())['fleets'])
    parser.add_argument('--fleet', choices=fleets, default='uniform',
                        help='robot geometry per car from config/robots.yaml (mixed: JetAcker, TurtleBot3 Waffle Pi, AgileX LIMO Ackermann)')
    parser.add_argument('--viewer', action='store_true')
    parser.add_argument('--graphics', choices=('auto', 'system', 'nvidia'),
                        default=os.environ.get('COORD_GRAPHICS', 'auto'),
                        help='viewer OpenGL selection; auto preserves working native GPUs and probes Linux offload')
    parser.add_argument('--render', action='store_true', help='save headless PNG previews')
    parser.add_argument('--overview', action='store_true', help='use a whole-campus camera')
    parser.add_argument('--camera', choices=CAMERAS, help='demo (default for cars), context, follow0/1/2, free or campus')
    parser.add_argument('--hide-hud', action='store_true', help='hide the controller/evaluator dashboard')
    parser.add_argument('--no-annotations', action='store_true', help='hide display-only car labels, arrows and goal markers')
    parser.add_argument('--solid-scenery', action='store_true', help='show opaque tree crowns; physical trunks always remain')
    parser.add_argument('--close-on-finish', action='store_true', help='close the live viewer when the run ends rather than holding its final result')
    parser.add_argument('--seconds', type=float)
    parser.add_argument('--seed', type=int, default=3)
    parser.add_argument('--delay')
    parser.add_argument('--loss')
    parser.add_argument('--params', type=Path, default=ROOT / 'config/params.yaml')
    parser.add_argument('--out', type=Path, default=ROOT / 'results')
    parser.add_argument('--crop', nargs=4, type=float, metavar=('XMIN', 'YMIN', 'XMAX', 'YMAX'))
    args = parser.parse_args(argv)
    from .map_profiles import scale_for, SCALED_SCENES
    map_scale = scale_for(args.map_profile)
    if args.map_profile != 'full':
        args.out = args.out / args.map_profile
    if args.fleet != 'uniform':
        args.out = args.out / f'fleet_{args.fleet}'
    if args.map_profile == 'scaled' and args.mode in ('three_car', 'check_routes') and args.scene not in SCALED_SCENES:
        parser.error(f'{args.scene} has no validated 1:10 route yet. Use --map full, or '
                     '--map scaled --mode sites to inspect the location. Vehicle and safety limits remain unchanged.')
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error('--seconds must be finite and positive')
    if args.crop and args.mode != 'inspect':
        parser.error('--crop requires --mode inspect')
    if args.camera and args.mode != 'three_car':
        parser.error('--camera applies to three-car runs; use --overview for map/site views')
    if args.mode == 'graphics':
        from .graphics import select_graphics
        try:
            report = select_graphics(mode=args.graphics)
        except ValueError as exc:
            parser.error(str(exc))
        print(json.dumps(report, indent=2))
        return 0 if report['renderer'].get('ok') else 1
    graphics_report = None
    if args.viewer:
        # Must precede all MuJoCo/OpenGL imports in this process.
        from .graphics import prepare_viewer_environment
        try:
            graphics_report = prepare_viewer_environment(mode=args.graphics)
        except ValueError as exc:
            parser.error(str(exc))
    if args.render and not args.viewer:
        os.environ.setdefault('MUJOCO_GL', 'egl')
    if args.mode == 'inspect':
        from .cloud import inspect, crop
        report = inspect(args.map_profile)
        if args.crop:
            report['crop'] = crop(args.crop, args.out / 'junction_crop.ply', scale=map_scale)
        write_json(args.out / 'pointcloud_inventory.json', report)
        print(json.dumps(report, indent=2))
        return 0
    if args.mode == 'check_routes':
        from .validation import check_routes
        report = check_routes(args.scene, map_profile=args.map_profile, fleet=args.fleet)
        write_json(args.out / f'{args.scene}_route_check.json', report)
        print(json.dumps(report, indent=2))
        return 0 if report['pass'] else 1
    import mujoco
    from .scene import build_model_xml, definition
    pointcloud = args.pointcloud or args.mode == 'pointcloud'
    output = args.out / (f'{args.backend}/{args.scene}' if args.mode == 'three_car' else
                         f'sites/{args.site}' if args.mode == 'sites' else args.mode)
    output.mkdir(parents=True, exist_ok=True)
    if graphics_report is not None:
        write_json(output / 'graphics.json', graphics_report)
    if args.mode == 'three_car':
        from coord_core.config import load_params
        from .runner import MuJoCoExperiment
        from .presentation import Presentation, save_demo_frame
        scenario, extra = definition(args.scene, args.map_profile)
        params = load_params(args.params, overrides={'cbf.backend': args.backend})
        network = extra['network']
        exp = MuJoCoExperiment(scenario, extra, params, seed=args.seed,
                              delay=args.delay or network['delay'], loss=args.loss or network['loss'],
                              visual_model=args.robot_model, pointcloud=pointcloud, map_profile=args.map_profile,
                              fleet=args.fleet)
        model, data, xml = exp.model, exp.data, exp.xml
        camera_mode = 'campus' if args.overview else args.camera or 'demo'
        display = {'camera': camera_mode, 'annotations': not args.no_annotations,
                   'show_hud': not args.hide_hud, 'solid_scenery': args.solid_scenery}
        write_json(output / 'presentation.json', {**display,
                   'display_only': True, 'map_profile': args.map_profile, 'map_scale': map_scale, 'controller_changed': False,
                   'live_keys': {'F6': 'camera presets', 'F7': 'follow next car',
                                 'F8': 'annotations', 'F9': 'cloud', 'F10': 'panel', 'Space': 'pause'}})
        if args.render:
            (output / 'controls.png').unlink(missing_ok=True)
            save_demo_frame(exp, output / 'start.png', **display)
        captured = False
        def capture_controls(world):
            nonlocal captured
            if args.render and not captured and world.data.time > 1.:
                states = [r['state'] for d in world.diags.values()
                          for r in d.get('lock', {}).get('regions', {}).values()]
                contention = 'WAITING_ACKS' in states and any(s in ('GRANTED', 'INSIDE') for s in states)
                if contention or world._brake_speed is not None:
                    save_demo_frame(world, output / 'controls.png', **display)
                    captured = True
        duration = min(args.seconds, scenario.duration) if args.seconds is not None else None
        if args.viewer:
            import mujoco.viewer
            presenter = Presentation(exp, **display)
            with mujoco.viewer.launch_passive(model, data, key_callback=presenter.key_callback,
                                             show_left_ui=False, show_right_ui=False) as viewer:
                started = time.monotonic()
                next_frame = 0.
                def sync(world):
                    nonlocal started, next_frame
                    if not viewer.is_running():
                        return False
                    capture_controls(world)
                    presenter.process_events()
                    if presenter.paused:
                        paused_at = time.monotonic()
                        while presenter.paused and viewer.is_running():
                            presenter.update_viewer(viewer)
                            viewer.sync()
                            time.sleep(.03)
                        started += time.monotonic() - paused_at
                        if not viewer.is_running():
                            return False
                    if world.data.time >= next_frame:
                        presenter.update_viewer(viewer)
                        viewer.sync()
                        next_frame = world.data.time + 1/30
                    time.sleep(max(0., world.data.time - (time.monotonic() - started)))
                summary = exp.run(duration=duration, on_step=sync)
                while viewer.is_running() and not args.close_on_finish:
                    presenter.update_viewer(viewer, summary=summary)
                    viewer.sync()
                    time.sleep(.03)
        else:
            summary = exp.run(duration=duration, on_step=capture_controls if args.render else None)
        if args.render:
            save_demo_frame(exp, output / 'preview.png', summary=summary, **display)
        write_json(output / 'summary.json', summary)
        with (output / 'trajectory.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(exp.rows[0]))
            writer.writeheader()
            writer.writerows(exp.rows)
        import numpy as np
        np.savez_compressed(output / 'replay_states.npz',
                            times=[s[0] for s in exp.snapshots], qpos=[s[1] for s in exp.snapshots])
        print(json.dumps(finite({k: summary[k] for k in ('scene', 'backend', 'fleet', 'pass', 'safety_pass',
                    'objective_pass', 'min_clearance_m', 'physical_contact_steps', 'finished_car_ids',
                    'first_request_span_s', 'pointcloud_overlay', 'leader_speed_at_brake_mps',
                    'settled_seconds', 'artificial_fixture_count')})))
        title = f'USC map | {args.backend} | {args.scene} | {"PASS" if summary["pass"] else "FAIL"} | t={data.time:.1f}s'
        code = 0 if summary['pass'] else 1
    else:
        site = None
        if args.mode == 'sites':
            from .map_sites import site_report
            site = site_report(args.site, args.map_profile)
            write_json(output / 'site.json', site)
        xml = build_model_xml(pointcloud=pointcloud, site=site, map_profile=args.map_profile)
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        if args.viewer:
            import mujoco.viewer
            with mujoco.viewer.launch_passive(model, data) as viewer:
                configure_viewer(viewer, model, args.overview, site=site)
                while viewer.is_running():
                    viewer.sync()
                    time.sleep(.02)
        title = f'USC map | {site["label"]}' if site else f'USC campus | {args.mode} | visual inspection'
        print(json.dumps({'mode': args.mode, 'map_profile': args.map_profile, 'map_scale': map_scale, 'geoms': model.ngeom, 'pointcloud_overlay': pointcloud}))
        code = 0
    (output / 'scene.xml').write_text(xml + '\n')
    if args.render and args.mode != 'three_car':
        save_preview(model, data, output / 'preview.png', title, overview=args.overview,
                     site=site if args.mode == 'sites' else None)
    print(f'Outputs: {output}')
    return code


def configure_viewer(viewer, model, overview=False, site=None):
    viewer.cam.lookat[:] = [0, 0, 0] if overview else model.stat.center
    from .map_profiles import model_scale
    viewer.cam.distance = 1800 * model_scale(model) if overview else model.stat.extent * 2.3
    viewer.cam.azimuth, viewer.cam.elevation = (90, -88) if overview else (62, -65)
    if site is not None:
        viewer.cam.azimuth, viewer.cam.elevation = 90, -88
    viewer.opt.geomgroup[3] = 0
    viewer.opt.geomgroup[4] = 1
