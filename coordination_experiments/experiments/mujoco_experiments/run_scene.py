#!/usr/bin/env python3
"""Inspect a MuJoCo scene; optional timed motion is a scripted prototype demo."""
from __future__ import annotations

import argparse
import csv
import json
import os
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, default=Path(__file__).parent / 'scenes/courtyard_prototype.xml')
    parser.add_argument('--viewer', action='store_true')
    parser.add_argument('--scripted-demo', action='store_true', help='prototype only; no CBF or scheduler')
    parser.add_argument('--seconds', type=float, default=12.)
    parser.add_argument('--out', type=Path, default=Path(__file__).parent / 'results/prototype')
    parser.add_argument('--render', action='store_true')
    args = parser.parse_args()
    if args.render and not args.viewer:
        os.environ.setdefault('MUJOCO_GL', 'egl')
    import mujoco
    import numpy as np
    from PIL import Image, ImageDraw
    model = mujoco.MjModel.from_xml_path(str(args.scene.resolve()))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    args.out.mkdir(parents=True, exist_ok=True)
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(camera)
    camera.lookat[:] = model.stat.center
    camera.distance = model.stat.extent * 2.1
    camera.azimuth, camera.elevation = 125, -48
    actuator_names = ('robot0_vx','robot0_vy','robot0_wz','robot1_vx','robot1_vy','robot1_wz')
    ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name) for name in actuator_names]
    if args.scripted_demo and (min(ids) < 0 or 'prototype' not in model.names.decode(errors='ignore').lower()):
        raise ValueError('Scripted motion requires the bundled prototype scene')
    renderer = mujoco.Renderer(model, height=600, width=900) if args.render else None
    frames, rows = [], []
    label = ('SYNTHETIC COURTYARD - NOT USC DATA' if 'prototype' in model.names.decode(errors='ignore').lower()
             else 'IMPORTED OBSERVED GEOMETRY - SIMPLIFIED VOXELS')
    started = time.monotonic()
    next_frame = 0.
    # The delay below only illustrates command transport; it is not calibrated dynamics.
    command_delay = .30

    def step():
        nonlocal next_frame
        t = float(data.time)
        if args.scripted_demo:
            delayed_t = max(0., t-command_delay)
            vx = .35 if command_delay <= t and delayed_t < 12 else 0.
            vy = .35 if 6 <= delayed_t < 18 else 0.
            data.ctrl[ids] = [vx, 0., 0., 0., vy, 0.]
        mujoco.mj_step(model, data)
        if data.time >= next_frame:
            rows.append([float(data.time), *data.qpos.tolist()])
            if renderer:
                renderer.update_scene(data, camera=camera)
                frame = Image.fromarray(renderer.render())
                draw = ImageDraw.Draw(frame)
                draw.rectangle((0, 0, 900, 47), fill=(17, 24, 33))
                draw.text((15, 9), label, fill='white')
                draw.text((15, 28), 'Scripted motion; CBF/scheduler not connected' if args.scripted_demo else 'Scene inspection; no controller running', fill=(184, 204, 220))
                frames.append(frame)
            next_frame += .2

    try:
        if args.viewer:
            import mujoco.viewer
            with mujoco.viewer.launch_passive(model, data) as viewer:
                viewer.cam.lookat[:] = camera.lookat
                viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = camera.distance, camera.azimuth, camera.elevation
                while viewer.is_running() and data.time < args.seconds:
                    tick = time.monotonic()
                    step()
                    viewer.sync()
                    time.sleep(max(0., model.opt.timestep - (time.monotonic() - tick)))
        else:
            while data.time < args.seconds:
                step()
    finally:
        if renderer:
            renderer.close()
    if frames:
        frames[min(len(frames)-1, 15)].save(args.out / 'preview.png')
        frames[0].save(args.out / 'preview.gif', save_all=True, append_images=frames[1:], duration=200, loop=0)
    with (args.out / 'trajectory.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_s', *[f'qpos_{i}' for i in range(model.nq)]])
        writer.writerows(rows)
    summary = {'scene': str(args.scene), 'mujoco_version': mujoco.__version__,
               'simulation_seconds': float(data.time), 'wall_seconds': time.monotonic()-started,
               'finite_state': bool(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()),
               'scene_label': label, 'scripted_demo': args.scripted_demo,
               'cbf_connected': False, 'scheduler_connected': False}
    (args.out / 'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
