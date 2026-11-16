#!/usr/bin/env python3
"""Run the four three-car MuJoCo coordination scenes with real CBF/lock code."""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
from pathlib import Path
import time

from coord_scene import ROOT, SCENES, definition
from coord_core.config import load_params


def finite(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: finite(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [finite(item) for item in value]
    return value


def render(experiment, output, summary):
    import mujoco
    from PIL import Image, ImageDraw
    model = experiment.model
    data = mujoco.MjData(model)
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(camera)
    camera.lookat[:] = model.stat.center
    camera.distance, camera.azimuth, camera.elevation = model.stat.extent*2.1, 125, -58
    frames = []
    with mujoco.Renderer(model, height=600, width=800) as renderer:
        for t, qpos in experiment.snapshots:
            data.qpos[:] = qpos
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera=camera)
            image = Image.fromarray(renderer.render())
            draw = ImageDraw.Draw(image)
            draw.rectangle((0, 0, 800, 66), fill=(17, 24, 33))
            draw.text((12, 8), f'{summary["scene"].upper()} | SYNTHETIC MAP | t={t:.1f}s', fill='white')
            draw.text((12, 27), 'Car 0 blue: simulated (future real) | Car 1 amber | Car 2 green', fill=(190, 209, 226))
            draw.text((12, 46), f'CBF={summary["backend"]} | delay={summary["network_delay"]} | robot={summary["robot_visual_model"]}', fill=(190, 209, 226))
            draw.rectangle((0, 571, 800, 600), fill=(17, 24, 33))
            verdict = 'PASS' if summary['pass'] else 'FAIL'
            draw.text((12, 580), f'Final result: {verdict} | min clearance {summary["min_clearance_m"]:.3f}m | overlap {summary["region_overlap_seconds"]:.3f}s',
                      fill=(130, 225, 160) if summary['pass'] else (255, 160, 140))
            frames.append(image)
    frames[len(frames)//2].save(output / 'preview.png')
    save_animation(frames, output / 'preview.gif')
    return frames


def save_animation(frames, path):
    from PIL import Image
    palette = frames[0].quantize(colors=192, dither=Image.Dither.NONE)
    indexed = [frame.quantize(palette=palette, dither=Image.Dither.NONE) for frame in frames]
    indexed[0].save(path, save_all=True, append_images=indexed[1:],
                    duration=180, loop=0, disposal=1, optimize=False)


def write_outputs(experiment, output, summary):
    import numpy as np
    output.mkdir(parents=True, exist_ok=True)
    (output / 'scene.xml').write_text(experiment.xml + '\n')
    (output / 'summary.json').write_text(json.dumps(finite(summary), indent=2, allow_nan=False)+'\n')
    np.savez_compressed(output / 'replay_states.npz',
                        times=[state[0] for state in experiment.snapshots],
                        qpos=[state[1] for state in experiment.snapshots])
    with (output / 'trajectory.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(experiment.rows[0]))
        writer.writeheader()
        writer.writerows(experiment.rows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', choices=(*SCENES, 'all'), default='intersection')
    parser.add_argument('--backend', choices=('legacy', 'lane_qp'), default='legacy')
    parser.add_argument('--variant', choices=('full','cbf_only','cbf_no_margin','fifo_only'), default='full')
    parser.add_argument('--robot-model', choices=('shaili', 'primitive'), default='shaili',
                        help="Shaili's local URDF visuals or the original primitive appearance")
    parser.add_argument('--params', type=Path)
    parser.add_argument('--seed', type=int, default=3)
    parser.add_argument('--delay', help='override scene-specific network delay')
    parser.add_argument('--loss', help='override scene-specific packet loss')
    parser.add_argument('--seconds', type=float, help='shorten a run; incomplete cases fail explicitly')
    parser.add_argument('--viewer', action='store_true')
    parser.add_argument('--render', action='store_true')
    parser.add_argument('--out', type=Path, default=ROOT / 'results/three_car')
    args = parser.parse_args(argv)
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds<=0):
        parser.error('--seconds must be finite and positive')
    if args.viewer and args.scene=='all':
        parser.error('Choose one scene for the interactive viewer; use --scene all --render for a gallery')
    if args.render and not args.viewer:
        os.environ.setdefault('MUJOCO_GL', 'egl')
    from coord_runner import MuJoCoExperiment
    params = load_params(args.params, overrides={'cbf.backend': args.backend})
    summaries, galleries = [], []
    for name in SCENES if args.scene=='all' else (args.scene,):
        scenario, extra = definition(name)
        network = extra.get('network', {})
        delay = args.delay if args.delay is not None else network.get('delay','const:0')
        loss = args.loss if args.loss is not None else network.get('loss','none')
        experiment = MuJoCoExperiment(scenario, extra, params, seed=args.seed,
                                     delay=delay, loss=loss, variant=args.variant, visual_model=args.robot_model)
        duration = min(args.seconds, scenario.duration) if args.seconds is not None else None
        if args.viewer:
            import mujoco.viewer
            with mujoco.viewer.launch_passive(experiment.model, experiment.data) as viewer:
                viewer.cam.lookat[:] = experiment.model.stat.center
                viewer.cam.distance = experiment.model.stat.extent*2.1
                viewer.cam.azimuth, viewer.cam.elevation = 125, -58
                start = time.monotonic()
                def sync(exp):
                    if not viewer.is_running():
                        return False
                    viewer.sync()
                    time.sleep(max(0., float(exp.data.time)-(time.monotonic()-start)))
                summary = experiment.run(duration=duration, on_step=sync)
        else:
            summary = experiment.run(duration=duration)
        output = args.out / args.backend / name
        write_outputs(experiment, output, summary)
        if args.render:
            galleries.append(render(experiment, output, summary))
        summaries.append(summary)
        print(json.dumps({key: summary[key] for key in ('scene','backend','pass','safety_pass','objective_pass',
                                                       'min_clearance_m','region_overlap_seconds','finished_car_ids',
                                                       'physical_contact_steps','first_request_span_s')}) ,flush=True)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / f'{args.backend}_summary.json').write_text(json.dumps(finite(summaries), indent=2, allow_nan=False)+'\n')
    if len(galleries)==4:
        from PIL import Image
        frames=[]
        for index in range(max(map(len,galleries))):
            canvas=Image.new('RGB',(1600,1200))
            for scene_index, gallery in enumerate(galleries):
                # Normalize progress per scene for a compact overview; each panel shows its own clock.
                frame_index=round(index*(len(gallery)-1)/(max(map(len,galleries))-1))
                canvas.paste(gallery[frame_index],((scene_index%2)*800,(scene_index//2)*600))
            frames.append(canvas)
        frames[len(frames)//2].save(args.out / f'{args.backend}_four_scenes.png')
        save_animation(frames, args.out / f'{args.backend}_four_scenes.gif')
    return 0 if all(summary['pass'] for summary in summaries) else 1


if __name__ == '__main__':
    raise SystemExit(main())
