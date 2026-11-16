#!/usr/bin/env python3
"""Rebuild demonstration routes from existing source road/path segments."""
from pathlib import Path
import copy
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run  # establish the campus-local runtime
from campus.map_sites import roads, site_report

ROADS = roads()
BASE = yaml.safe_load((ROOT / 'config/hard_brake.yaml').read_text())


def unit(a, b):
    d = np.asarray(b, dtype=float) - a
    return d / np.linalg.norm(d)


def lane(center, direction, start, end, offset):
    right = np.array([direction[1], -direction[0]])
    return [(np.asarray(center) + direction * s + right * offset).tolist() for s in (start, end)]


def save(name, site_name, paths, starts, region=True):
    site = site_report(site_name)
    raw = {k: copy.deepcopy(BASE[k]) for k in ('plant', 'network')}
    raw.update(name=name, duration=180., map_site=site,
               frame={'type': 'local_ENU_metres', 'origin_lat': 34.0216, 'origin_lon': -118.2855,
                      'route_status': 'clipped source centerlines / within-road lane offsets; no new road geometry'},
               paths=[{'id': i, 'points': np.round(p, 8).tolist()} for i, p in enumerate(paths)],
               cars=[{'id': i, 'path': i, 's0': s, 'v_des': .35} for i, s in enumerate(starts)],
               regions=[], view={'centre': site['center'], 'extent': 14})
    if region:
        x, y, _ = site['center']
        raw['regions'] = [{'id': 0, 'box': [x-2.5, y-2.5, x+2.5, y+2.5], 'stop_offset': .5}]
    (ROOT / 'config' / f'{name}.yaml').write_text(yaml.safe_dump(raw, sort_keys=False))
    return raw


# Existing Downey Way source segment; two directions occupy halves of its
# represented 5 m surface. Watt Way's southern approach is another source segment.
downey = ROADS[36]['points']
east = unit(*downey)
center = np.array(site_report('intersection')['center'][:2])
south = ROADS[169]['points']
north = unit(south[-2], south[-1])
cycle_north = unit(ROADS[10]['points'][0], ROADS[10]['points'][1])
south_lane = [lane(center, north, -10, 0, 1.25)[0], center.tolist(),
              lane(center, cycle_north, 0, 10, .625)[-1]]
paths = [lane(center, east, -10, 10, 1.25),
         south_lane,
         lane(center, -east, -10, 10, 1.25)]
save('intersection', 'intersection', paths, [.5, .49, .48])
delayed = save('delay_window', 'intersection', paths, [4., 3.99, 3.98])
from fastsim.dynamics import Path as LanePath
from coord_core.config import load_params
params = load_params(ROOT / 'config/params.yaml')
for car, route in zip(delayed['cars'], delayed['paths']):
    entry, _ = LanePath(route['id'], route['points']).interval_in_box(delayed['regions'][0]['box'])
    car['s0'] = entry - .5 - params.lock.approach_horizon - .7 - car['id'] * .01
delayed['network']['delay'] = 'const:0.15'
(ROOT / 'config/delay_window.yaml').write_text(yaml.safe_dump(delayed, sort_keys=False))

# Straight, mapped Downey Way segment, well away from the junction. One shared
# path keeps the original three-car braking event and nominal target speeds.
brake_center = np.asarray(downey[0]) + 100 * east
brake_path = lane(brake_center, east, -10, 10, 1.25)
braking = save('hard_brake', 'hard_brake', [brake_path], [6., 4.5, 3.], region=False)
for car in braking['cars']:
    car['path'] = 0
    car['v_des'] = .35 if car['id'] == 0 else .45
braking['event'] = {'type': 'hard_brake', 'car_id': 0, 'at_s': 8.}
braking['duration'] = 30.
braking['view']['centre'] = [*brake_center.tolist(), 0]
(ROOT / 'config/hard_brake.yaml').write_text(yaml.safe_dump(braking, sort_keys=False))

# An actual shared vertex in source lines 449/454. All routes stay on the
# represented footpaths. Goals lie along the same existing outgoing segment:
# deliberately stagger arrivals (0, then 2, then 1) rather than invent pullouts.
junction = np.array([-28.8, 61.1])
incoming = unit([-8.8, 50.3], junction)
outgoing = unit(junction, [-73.4, 78.])
main_start = junction - incoming * 10
merge_paths = [[main_start.tolist(), junction.tolist(), (junction + 6*outgoing).tolist()],
               [[-18.5, 67.6], junction.tolist(), (junction + 3*outgoing).tolist()],
               [main_start.tolist(), junction.tolist(), (junction + 4.5*outgoing).tolist()]]
merging = save('merge', 'merge', merge_paths, [3., .5, 1.5])
merging['regions'][0]['box'] = (junction - 2).tolist() + (junction + 2).tolist()
merging['arrival_design'] = 'Staggered requests; expected grant order 0, 2, 1. Shared outgoing path, no invented parking branches.'
(ROOT / 'config/merge.yaml').write_text(yaml.safe_dump(merging, sort_keys=False))
print('Rebuilt four demonstrations from map source geometry. Corridor remains review-only.')
