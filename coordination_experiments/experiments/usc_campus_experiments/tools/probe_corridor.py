#!/usr/bin/env python3
"""Cast left/right mj_ray probes along one mapped centerline and name what they hit."""
from pathlib import Path
import argparse
import json
import math
import sys

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run  # noqa: F401  (puts src/ and vendor/ on sys.path)
from campus.map_sites import roads
from campus.scene import build_model_xml
from coord_core.config import load_params

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--line', type=int, default=359, help='source_line of the mapped road')
parser.add_argument('--center', type=float, nargs=2, default=(370.92, 287.55), metavar=('X', 'Y'))
parser.add_argument('--half-span', type=float, default=3.0)
parser.add_argument('--step', type=float, default=0.1)
parser.add_argument('--heights', type=float, nargs='+', default=(0.05, 0.13, 0.30))
parser.add_argument('--fan', type=float, default=3.0, help='radius (m) of a 360-degree ray fan at the center')
args = parser.parse_args()

params = load_params(ROOT / 'config/params.yaml')
need = 4 * params.vehicle.radius + params.cbf.d_min
model = mujoco.MjModel.from_xml_string(build_model_xml())
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
# Same groups as find_natural_bottlenecks.py: 0 (buildings/trees) and 3 (LiDAR/pointcloud).
groups = np.array([1, 0, 0, 1, 0, 0], dtype=np.uint8)


def geom_label(gid):
    if gid < 0:
        return None
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid)
    body = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[gid]))
    return {'geom': name or f'#{gid}', 'body': body, 'group': int(model.geom_group[gid]),
            'type': mujoco.mjtGeom(int(model.geom_type[gid])).name.removeprefix('mjGEOM_').lower(),
            'size': [round(float(v), 3) for v in model.geom_size[gid]],
            'pos': [round(float(v), 3) for v in data.geom_xpos[gid]]}


def ray(origin, direction):
    gid = np.array([-1], dtype=np.int32)
    dist = float(mujoco.mj_ray(model, data, origin, direction, groups, 1, -1, gid))
    return dist, int(gid[0])


road = next(r for r in roads() if r['source_line'] == args.line)
points = np.asarray(road['points'], dtype=float)[:, :2]
points = np.hstack([points, np.zeros((len(points), 1))])
center = np.array([*args.center, 0.])
best = None
for index, (a, b) in enumerate(zip(points, points[1:])):
    seg = b - a
    t = np.clip(np.dot(center - a, seg) / np.dot(seg, seg), 0, 1)
    d = np.linalg.norm(a + t * seg - center)
    if best is None or d < best[0]:
        best = (d, index, a + t * seg)
_, seg_index, foot = best
a, b = points[seg_index], points[seg_index + 1]
direction = (b - a) / np.linalg.norm(b - a)
normal = np.array([-direction[1], direction[0], 0.])

rows = []
for s in np.arange(-args.half_span, args.half_span + 1e-9, args.step):
    p = foot + s * direction
    row = {'s': round(float(s), 3), 'x': round(float(p[0]), 3), 'y': round(float(p[1]), 3)}
    for z in args.heights:
        left, lg = ray(np.array([p[0], p[1], z]), normal)
        right, rg = ray(np.array([p[0], p[1], z]), -normal)
        row[f'z{z:g}'] = {'left_m': round(left, 3), 'left_hit': geom_label(lg),
                          'right_m': round(right, 3), 'right_hit': geom_label(rg),
                          'width_m': round(left + right, 3) if min(left, right) >= 0 else None}
    rows.append(row)

fan = {}
z0 = 0.13
for deg in range(0, 360, 5):
    th = math.radians(deg)
    d = np.array([math.cos(th), math.sin(th), 0.])
    dist, gid = ray(np.array([foot[0], foot[1], z0]), d)
    if 0 <= dist <= args.fan:
        label = geom_label(gid)
        fan.setdefault(label['geom'], {**label, 'bearings_deg': [], 'min_m': dist})
        fan[label['geom']]['bearings_deg'].append(deg)
        fan[label['geom']]['min_m'] = round(min(fan[label['geom']]['min_m'], dist), 3)

print(f"line {args.line} ({road['kind']}), segment {seg_index}, foot ({foot[0]:.2f}, {foot[1]:.2f}), "
      f"heading {math.degrees(math.atan2(direction[1], direction[0])):.1f} deg, two-robot width {need:.2f} m")
zc = f'z{0.13:g}' if 0.13 in args.heights else f'z{args.heights[0]:g}'
print(f"{'s':>6} {'left':>6} {'right':>6} {'width':>6}  left_hit / right_hit  ({zc})")
for row in rows:
    r = row[zc]
    lh = r['left_hit']['geom'] if r['left_hit'] else '-'
    rh = r['right_hit']['geom'] if r['right_hit'] else '-'
    w = f"{r['width_m']:.3f}" if r['width_m'] is not None else '  inf'
    print(f"{row['s']:6.2f} {r['left_m']:6.2f} {r['right_m']:6.2f} {w:>6}  {lh} / {rh}")
print(f'\nobstacles within {args.fan} m of the center (360-degree fan, z={z0}):')
for g in fan.values():
    print(f"  {g['geom']:<28} body={g['body']} group={g['group']} {g['type']} size={g['size']} "
          f"pos={g['pos']} min={g['min_m']} m bearings={g['bearings_deg'][0]}..{g['bearings_deg'][-1]}")

out = ROOT / f'results/map_sites/corridor_probe_line{args.line}.json'
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(json.dumps({'line': args.line, 'kind': road['kind'], 'segment': seg_index,
                           'foot': foot[:2].tolist(), 'heading': direction[:2].tolist(),
                           'required_two_robot_width_m': need, 'groups': [0, 3],
                           'rows': rows, 'fan': list(fan.values())}, indent=2) + '\n')
print(f'\nreport: {out}')
