"""Map viewer, point-cloud inspection, and decentralized campus experiments."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import time

from . import SCENES, SITE_IDS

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
        camera.distance, camera.azimuth, camera.elevation = 1800, 90, -88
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
    parser.add_argument('--mode', choices=('map', 'pointcloud', 'three_car', 'inspect', 'check_routes', 'sites'), default='three_car')
    parser.add_argument('--scene', choices=SCENES, default='intersection')
    parser.add_argument('--site', choices=SITE_IDS, default='intersection', help='existing map location for --mode sites')
    parser.add_argument('--backend', choices=('legacy', 'lane_qp'), default='legacy')
    parser.add_argument('--pointcloud', action='store_true', help='include the visual overlay with three cars')
    parser.add_argument('--robot-model', choices=('shaili', 'primitive'), default='shaili')
    parser.add_argument('--viewer', action='store_true')
    parser.add_argument('--render', action='store_true', help='save headless PNG previews')
    parser.add_argument('--overview', action='store_true', help='use a whole-campus camera')
    parser.add_argument('--seconds', type=float)
    parser.add_argument('--seed', type=int, default=3)
    parser.add_argument('--delay')
    parser.add_argument('--loss')
    parser.add_argument('--params', type=Path, default=ROOT / 'config/params.yaml')
    parser.add_argument('--out', type=Path, default=ROOT / 'results')
    parser.add_argument('--crop', nargs=4, type=float, metavar=('XMIN', 'YMIN', 'XMAX', 'YMAX'))
    args = parser.parse_args(argv)
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error('--seconds must be finite and positive')
    if args.crop and args.mode != 'inspect':
        parser.error('--crop requires --mode inspect')
    if args.render and not args.viewer:
        os.environ.setdefault('MUJOCO_GL', 'egl')
    if args.mode == 'inspect':
        from .cloud import inspect, crop
        report = inspect()
        if args.crop:
            report['crop'] = crop(args.crop, args.out / 'junction_crop.ply')
        write_json(args.out / 'pointcloud_inventory.json', report)
        print(json.dumps(report, indent=2))
        return 0
    if args.mode == 'check_routes':
        from .validation import check_routes
        report = check_routes(args.scene)
        write_json(args.out / f'{args.scene}_route_check.json', report)
        print(json.dumps(report, indent=2))
        return 0 if report['pass'] else 1
    import mujoco
    from .scene import build_model_xml, definition
    pointcloud = args.pointcloud or args.mode == 'pointcloud'
    output = args.out / (f'{args.backend}/{args.scene}' if args.mode == 'three_car' else
                         f'sites/{args.site}' if args.mode == 'sites' else args.mode)
    output.mkdir(parents=True, exist_ok=True)
    if args.mode == 'three_car':
        from coord_core.config import load_params
        from .runner import MuJoCoExperiment
        scenario, extra = definition(args.scene)
        params = load_params(args.params, overrides={'cbf.backend': args.backend})
        network = extra['network']
        exp = MuJoCoExperiment(scenario, extra, params, seed=args.seed,
                              delay=args.delay or network['delay'], loss=args.loss or network['loss'],
                              visual_model=args.robot_model, pointcloud=pointcloud)
        model, data, xml = exp.model, exp.data, exp.xml
        if args.render:
            save_preview(model, data, output / 'start.png', 'USC map | ' + extra['map_site']['label'] + ' | three robots')
        duration = min(args.seconds, scenario.duration) if args.seconds is not None else None
        if args.viewer:
            import mujoco.viewer
            with mujoco.viewer.launch_passive(model, data) as viewer:
                configure_viewer(viewer, model, args.overview)
                started = time.monotonic()
                def sync(world):
                    if not viewer.is_running():
                        return False
                    viewer.sync()
                    time.sleep(max(0., world.data.time - (time.monotonic() - started)))
                summary = exp.run(duration=duration, on_step=sync)
        else:
            summary = exp.run(duration=duration)
        write_json(output / 'summary.json', summary)
        with (output / 'trajectory.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(exp.rows[0]))
            writer.writeheader()
            writer.writerows(exp.rows)
        import numpy as np
        np.savez_compressed(output / 'replay_states.npz',
                            times=[s[0] for s in exp.snapshots], qpos=[s[1] for s in exp.snapshots])
        print(json.dumps(finite({k: summary[k] for k in ('scene', 'backend', 'pass', 'safety_pass',
                    'objective_pass', 'min_clearance_m', 'physical_contact_steps', 'finished_car_ids',
                    'first_request_span_s', 'pointcloud_overlay', 'leader_speed_at_brake_mps',
                    'settled_seconds', 'artificial_fixture_count')})))
        title = f'USC map | {args.backend} | {args.scene} | {"PASS" if summary["pass"] else "FAIL"} | t={data.time:.1f}s'
        code = 0 if summary['pass'] else 1
    else:
        site = None
        if args.mode == 'sites':
            from .map_sites import site_report
            site = site_report(args.site)
            write_json(output / 'site.json', site)
        xml = build_model_xml(pointcloud=pointcloud, site=site)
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
        print(json.dumps({'mode': args.mode, 'geoms': model.ngeom, 'pointcloud_overlay': pointcloud}))
        code = 0
    (output / 'scene.xml').write_text(xml + '\n')
    if args.render:
        save_preview(model, data, output / 'preview.png', title, overview=args.overview,
                     site=site if args.mode == 'sites' else None)
    print(f'Outputs: {output}')
    return code


def configure_viewer(viewer, model, overview=False, site=None):
    viewer.cam.lookat[:] = [0, 0, 0] if overview else model.stat.center
    viewer.cam.distance = 1800 if overview else model.stat.extent * 2.3
    viewer.cam.azimuth, viewer.cam.elevation = (90, -88) if overview else (62, -65)
    if site is not None:
        viewer.cam.azimuth, viewer.cam.elevation = 90, -88
    viewer.opt.geomgroup[3] = 0
    viewer.opt.geomgroup[4] = 1
