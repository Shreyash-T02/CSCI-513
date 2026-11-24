"""Locations and route geometry read from the supplied map, without added roads."""
from pathlib import Path
import hashlib

import numpy as np
import yaml
from .map_profiles import scale_for

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'assets/map/source/usc_osm.txt'


def roads(map_profile='full'):
    scale = scale_for(map_profile)
    result = []
    for line, text in enumerate(SOURCE.read_text().splitlines(), 1):
        fields = text.split('|')
        if fields[0] != 'H':
            continue
        result.append({'index': len(result), 'source_line': line,
                       'kind': fields[1], 'model_width_m': float(fields[2]) * scale,
                       'points': [[float(v) * scale for v in p.split(',')] for p in fields[3].split()]})
    return result


def sites(map_profile='full'):
    scale_for(map_profile)
    catalog = yaml.safe_load((ROOT / 'config/map_sites.yaml').read_text())
    if hashlib.sha256(SOURCE.read_bytes()).hexdigest() != catalog['source_sha256']:
        raise ValueError('Map source changed; review site selections before rebuilding routes')
    result = catalog['sites']
    overrides = ROOT / 'config/scaled/map_sites.yaml'
    if map_profile == 'scaled' and overrides.is_file():
        selected = yaml.safe_load(overrides.read_text())
        if (selected['source_sha256'] != catalog['source_sha256']
                or selected['coordinate_frame'] != 'source_ENU_metres'):
            raise ValueError('Scaled site selections must match the source map and coordinate frame')
        result.update(selected['sites'])
    return result


def site_report(name, map_profile='full'):
    site = dict(sites(map_profile)[name])
    scale = scale_for(map_profile)
    site['center'] = [float(v) * scale for v in site['center']]
    site['extent'] *= scale
    site['map_profile'] = map_profile
    site['map_scale'] = scale
    all_roads = roads(map_profile)
    site['source_roads'] = [all_roads[i] for i in site['road_indices']]
    site['source_sha256'] = hashlib.sha256(SOURCE.read_bytes()).hexdigest()
    site['source_file'] = 'assets/map/source/usc_osm.txt'
    site['map_units'] = 'simulation metres; source coordinates multiplied by map_scale; robot unchanged'
    if map_profile == 'scaled' and not site.get('selected_for_scaled_routes'):
        site['status'] = 'inspection only; original demonstration feasibility does not transfer to 1:10'
    return site


def surface_segments(indices, map_profile='full'):
    segments = []
    all_roads = roads(map_profile)
    for i in indices:
        road = all_roads[i]
        for a, b in zip(road['points'], road['points'][1:]):
            if np.linalg.norm(np.asarray(b) - a) > 1e-9:
                segments.append((a, b, road['model_width_m']))
    return segments


def surface_excess(points, segments, radius):
    """Disc extent outside the union of source centerline/width road buffers.

    This uses widths represented in the source map, not independently surveyed
    road boundaries. It is an evaluator diagnostic and never feeds the agents.
    `radius` is one value for every point or one value per point.
    """
    start = np.asarray([s[0] for s in segments])
    delta = np.asarray([s[1] for s in segments]) - start
    widths = np.asarray([s[2] for s in segments])
    relative = np.asarray(points)[:, None, :] - start
    fraction = np.clip(np.sum(relative * delta, axis=2) / np.sum(delta * delta, axis=1), 0., 1.)
    distance = np.linalg.norm(relative - fraction[..., None] * delta, axis=2)
    radius = np.asarray(radius, dtype=float)
    return np.min(distance + (radius[:, None] if radius.ndim else radius) - widths / 2., axis=1)
