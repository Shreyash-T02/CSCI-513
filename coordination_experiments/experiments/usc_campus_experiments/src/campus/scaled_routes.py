"""Lane annotations derived from connected roads already in the 1:10 map."""
import copy

import numpy as np
import yaml

from .map_sites import ROOT, roads, site_report
from fastsim.dynamics import Path
from coord_core.config import load_params


def clipped_arm(points, length):
    """Walk outwards from the real shared vertex; never extend a source segment."""
    points = np.asarray(points, dtype=float)
    path = Path(0, points)
    if path.length < length:
        raise ValueError(f'Source arm only {path.length:.3f} m; requested {length:.3f} m')
    return np.vstack([points[path.cum < length - 1e-9], path.pos(length)])


def right_lane(points, offset):
    """Offset a gentle source polyline, intersecting adjacent offset segments."""
    points = np.asarray(points, dtype=float)
    directions = np.diff(points, axis=0)
    directions /= np.linalg.norm(directions, axis=1)[:, None]
    normals = np.column_stack([directions[:, 1], -directions[:, 0]])
    result = [points[0] + offset*normals[0]]
    for i, point in enumerate(points[1:-1], 1):
        bisector = normals[i-1] + normals[i]
        denominator = np.dot(bisector, normals[i])
        if denominator < .5:
            raise ValueError('Source bend is too sharp for this lane construction')
        result.append(point + offset*bisector/denominator)
    return np.vstack([result, points[-1] + offset*normals[-1]])


def intersection_definitions():
    """Return the existing intersection and delayed-request experiments on this site."""
    source = roads('scaled')
    site = site_report('intersection', 'scaled')
    center = np.asarray(site['center'][:2])
    # Explicit source order, starting at the junction. The southern approach needs
    # both connected pieces; its first source segment alone is only 2.52 m long.
    arms = {
        'west': np.asarray(source[134]['points']),
        'east': np.asarray(source[142]['points'][::-1]),
        'south': np.asarray(source[18]['points'][::-1] + source[121]['points'][::-1][1:]),
        'north': np.asarray(source[124]['points'][::-1]),
    }
    if any(not np.allclose(a[0], center) for a in arms.values()):
        raise ValueError('Selected roads no longer share the catalogued junction')
    arms = {name: clipped_arm(points, 6.) for name, points in arms.items()}
    # A 0.4 m offset leaves 0.1 m represented-surface edge clearance on the
    # narrowest 1.4 m road for a radius-0.2 m footprint. No physical lane is added.
    west_east = np.vstack([arms['west'][::-1], arms['east'][1:]])
    south_north = np.vstack([arms['south'][::-1], arms['north'][1:]])
    routes = [right_lane(west_east, .4), right_lane(south_north, .4),
              right_lane(west_east[::-1], .4)]
    template = yaml.safe_load((ROOT / 'config/scaled/hard_brake.yaml').read_text())
    raw = {k: copy.deepcopy(template[k]) for k in ('plant', 'network', 'frame')}
    raw.update(name='intersection', duration=180., map_site=site,
               motion_contract='forward_lane_stopping_tubes',
               paths=[{'id': i, 'points': np.round(points, 10).tolist()}
                      for i, points in enumerate(routes)],
               cars=[{'id': i, 'path': i, 's0': .1 - .01*i, 'v_des': .35} for i in range(3)],
               # Enclose the oblique crossing's complete close-approach area,
               # including the unchanged required pairwise clearance.
               regions=[{'id': 0, 'box': [*(center-1.5).tolist(), *(center+1.5).tolist()],
                         'stop_offset': .5}],
               view={'centre': site['center'], 'extent': 9.},
               route_construction={'arm_length_m': 6., 'right_lane_offset_m': .4,
                                   'source_arms': {'west': [134], 'east': [142],
                                                   'south': [18, 121], 'north': [124]}})
    delayed = copy.deepcopy(raw)
    delayed['name'] = 'delay_window'
    delayed['network']['delay'] = 'const:0.15'
    params = load_params(ROOT / 'config/params.yaml')
    for car, route in zip(delayed['cars'], delayed['paths']):
        path = Path(route['id'], route['points'])
        entry, _ = path.interval_in_box(delayed['regions'][0]['box'])
        car['s0'] = entry - .5 - params.lock.approach_horizon - .7 - car['id']*.01
        if car['s0'] < 0:
            raise ValueError('Mapped approach does not have space for delayed-request staging')
    return {'intersection': raw, 'delay_window': delayed}
