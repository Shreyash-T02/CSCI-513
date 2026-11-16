#!/usr/bin/env python3
"""Screen existing mapped paths for fixture-free robot bottleneck candidates."""
from pathlib import Path
import argparse
import json
import math
import sys

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run
from campus.map_sites import roads
from campus.scene import build_model_xml, definition
from coord_core.config import load_params

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--spacing', type=float, default=1.)
args = parser.parse_args()
if not math.isfinite(args.spacing) or args.spacing <= 0:
    parser.error('--spacing must be finite and positive')
params = load_params(ROOT / 'config/params.yaml')
radius = params.vehicle.radius
map_model = mujoco.MjModel.from_xml_string(build_model_xml())
map_data = mujoco.MjData(map_model)
mujoco.mj_forward(map_model, map_data)
scenario, extra = definition('hard_brake')
probe_model = mujoco.MjModel.from_xml_string(build_model_xml(scenario, extra, params, visual_model='primitive'))
probe_data = mujoco.MjData(probe_model)
indices = [int(probe_model.joint('car0_'+axis).qposadr[0]) for axis in ('x', 'y', 'yaw')]
body = probe_model.body('car0').id
groups = np.array([1, 0, 0, 1, 0, 0], dtype=np.uint8)
samples, apparent, usable = 0, [], []
for road in roads():
    if road['kind'] not in ('footway', 'cycleway', 'service', 'pedestrian', 'path'):
        continue
    points = np.asarray(road['points'])
    for index, (a, b) in enumerate(zip(points, points[1:])):
        length = np.linalg.norm(b-a)
        if length < .1:
            continue
        direction = (b-a)/length
        normal = np.array([-direction[1], direction[0], 0.])
        for distance in np.linspace(0, length, max(2, int(length/args.spacing)+1)):
            point = a + distance*direction
            if abs(point[0]) > 550 or abs(point[1]) > 450:
                continue
            samples += 1
            origin = np.array([*point, .13])
            gaps = []
            for sign in (1, -1):
                gid = np.array([-1], dtype=np.int32)
                gaps.append(float(mujoco.mj_ray(map_model, map_data, origin, sign*normal, groups, 1, -1, gid)))
            # Two 0.4 m bodies plus d_min need 1.1 m. Rays from inside an
            # obstacle can return misleading exit distances on both sides;
            # validate the complete probe cylinder before accepting any hit.
            if min(gaps) <= radius+.01 or sum(gaps) >= 4*radius+params.cbf.d_min:
                continue
            probe_data.qpos[indices] = [*point, math.atan2(direction[1], direction[0])]
            mujoco.mj_forward(probe_model, probe_data)
            contact = any(body in probe_model.geom_bodyid[probe_data.contact[k].geom]
                          for k in range(probe_data.ncon))
            entry = {'source_line': road['source_line'], 'segment': index,
                     'position': point.tolist(), 'cross_section_width_m': sum(gaps),
                     'probe_collision': contact}
            apparent.append(entry)
            if not contact:
                usable.append(entry)
report = {'spacing_m': args.spacing, 'samples': samples,
          'required_two_robot_width_m': 4*radius+params.cbf.d_min,
          'apparent_pinches': apparent, 'collision_free_candidates': usable,
          'scope': 'Sampled source centerlines in the campus bounds. This is not an exhaustive free-space search or proof of single-lane suitability.'}
out = ROOT / 'results/map_sites/bottleneck_search.json'
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(json.dumps(report, indent=2)+'\n')
print(json.dumps({'samples': samples, 'apparent_pinches': len(apparent),
                  'collision_free_candidates': len(usable), 'report': str(out)}, indent=2))
