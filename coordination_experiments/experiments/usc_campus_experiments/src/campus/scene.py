"""Campus MJCF composition and public, map-frame route definitions."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from fastsim.scenarios import load_scenario
from . import SCENES, robot_visuals
from .map_profiles import directory, scale_for, SCALED_SCENES

ROOT = Path(__file__).resolve().parents[2]
MAP = ROOT / 'assets/map'
COLORS = ((.12, .52, .85, 1), (.97, .60, .12, 1), (.28, .72, .38, 1))


def vector(values):
    return ' '.join(f'{float(x):.10g}' for x in values)


def definition(name, map_profile='full'):
    if name not in SCENES:
        raise ValueError(f'Unknown campus scene: {name}')
    scale_for(map_profile)
    if map_profile == 'scaled' and name not in SCALED_SCENES:
        raise ValueError(f'{name} has no validated 1:10 route yet. Use --map full for this experiment, '
                         'or --map scaled --mode sites to inspect its mapped location. '
                         'Robot footprint and safety bounds are unchanged.')
    folder = ROOT / 'config' / 'scaled' if map_profile == 'scaled' else ROOT / 'config'
    path = folder / f'{name}.yaml'
    return load_scenario(str(path)), yaml.safe_load(path.read_text())


def expand(path):
    """Inline local includes so generated models can resolve every asset explicitly."""
    root = ET.parse(path).getroot()
    for parent in list(root.iter()):
        for child in list(parent):
            if child.tag == 'include':
                index = list(parent).index(child)
                included = expand(path.parent / child.attrib['file'])
                parent.remove(child)
                for offset, item in enumerate(included):
                    parent.insert(index + offset, item)
    return root


def map_tree(pointcloud=False, map_profile='full'):
    map_dir = directory(map_profile)
    if map_profile == 'scaled':
        root = expand(map_dir / 'usc_map_1to10.xml')
        if pointcloud:
            overlay = expand(map_dir / 'usc_pointcloud_overlay_1to10.xml')
            for child in overlay:
                root.append(child)
    else:
        root = expand(map_dir / ('usc_map_pointcloud.xml' if pointcloud else 'usc_map.xml'))
    # MuJoCo compiler directories apply to the whole composed model. Resolve them
    # at runtime, so moving this folder never requires editing imported assets.
    for compiler in root.findall('compiler'):
        root.remove(compiler)
    ET.SubElement(root, 'compiler', angle='radian', meshdir=str(map_dir / 'assets'),
                  texturedir=str(map_dir / 'assets'))
    # Imported XML uses degrees for Euler rotations. Convert those before choosing
    # radians for the generated lane plants and URDF visuals.
    for node in root.iter():
        if map_profile == 'full' and 'euler' in node.attrib:
            node.set('euler', vector(np.radians([float(x) for x in node.get('euler').split()])))
        # No angular joint/actuator ranges are present in the vehicle-free map.
    return root


def build_model_xml(scenario=None, extra=None, params=None, visual_model='shaili', pointcloud=False, site=None, map_profile='full',
                    fleet='uniform'):
    root = map_tree(pointcloud, map_profile)
    if site is not None:
        root.find('statistic').set('center', vector(site['center']))
        root.find('statistic').set('extent', str(site['extent']))
    if scenario is None:
        return ET.tostring(root, encoding='unicode')
    if visual_model not in ('shaili', 'primitive'):
        raise ValueError('Unknown robot visual model')
    if extra.get('fixtures'):
        raise ValueError('Campus demonstrations must use existing map geometry; artificial fixtures are not allowed')
    # Separate decorative crowns from physical trunks for clear demo views.
    # Source assets, collision masks, vertices and dynamics are unchanged.
    for canopy in root.findall("./default/default[@class='tree_canopy']/geom"):
        canopy.set('group', '5')
    for geom in root.iter('geom'):
        if geom.get('name', '').startswith('pc_h'):
            geom.set('rgba', vector([*map(float, geom.get('rgba').split()[:3]), .22]))
    root.set('model', f'USC map-derived {scenario.name}')
    root.find('option').set('timestep', str(extra['plant']['timestep']))
    root.find('statistic').set('center', vector(extra['view']['centre']))
    root.find('statistic').set('extent', str(extra['view']['extent']))
    world = ET.SubElement(root, 'worldbody')
    asset = ET.SubElement(root, 'asset')
    robots = dict(zip((c.id for c in scenario.cars), robot_visuals.fleet(fleet)))
    if visual_model == 'shaili':
        robot_visuals.add_assets(asset, robots.values())
    for pid, path in scenario.paths.items():
        for index, (start, end) in enumerate(zip(path.points[:-1], path.points[1:])):
            ET.SubElement(world, 'geom', name=f'route_{pid}_{index}', type='capsule',
                          fromto=vector([*start, .035, *end, .035]), size='.025',
                          rgba=vector(COLORS[pid]), contype='0', conaffinity='0', group='4')
    for rid, (x0, y0, x1, y1) in scenario.boxes.items():
        ET.SubElement(world, 'site', name=f'region_{rid}', type='box',
                      pos=vector([(x0+x1)/2, (y0+y1)/2, .02]),
                      size=vector([(x1-x0)/2, (y1-y0)/2, .015]), rgba='.15 .55 .85 .18')
    for region in scenario.regions:
        for pid in region.intervals:
            path = scenario.paths[pid]
            point = np.asarray(path.pos(region.s_stop(pid)))
            yaw = path.heading(region.s_stop(pid))
            normal = .45 * np.array([-np.sin(yaw), np.cos(yaw)])
            ET.SubElement(world, 'geom', type='capsule',
                          fromto=vector([*(point-normal), .04, *(point+normal), .04]),
                          size='.025', rgba='.95 .2 .15 1', contype='0', conaffinity='0', group='4')
    plant = extra['plant']
    actuator = ET.SubElement(root, 'actuator')
    for spec, color in zip(scenario.cars, COLORS):
        cid = spec.id
        body = ET.SubElement(world, 'body', name=f'car{cid}', pos='0 0 .13')
        ET.SubElement(body, 'inertial', pos='0 0 0', mass=str(plant['mass']),
                      diaginertia=vector(plant['inertia']))
        for axis, direction in (('x', '1 0 0'), ('y', '0 1 0'), ('yaw', '0 0 1')):
            ET.SubElement(body, 'joint', name=f'car{cid}_{axis}',
                          type='hinge' if axis == 'yaw' else 'slide', axis=direction)
            force = plant['yaw_force'] if axis == 'yaw' else plant['mass'] * min(params.vehicle.a_max, params.vehicle.a_brake)
            limit = plant['yaw_rate'] if axis == 'yaw' else params.vehicle.v_max
            ET.SubElement(actuator, 'velocity', name=f'car{cid}_{axis}', joint=f'car{cid}_{axis}',
                          kv=str(plant['yaw_gain'] if axis == 'yaw' else plant['velocity_gain']),
                          ctrlrange=vector([-limit, limit]), forcerange=vector([-force, force]))
        ET.SubElement(body, 'geom', name=f'car{cid}_collision', type='cylinder',
                      size=f'{robot_visuals.radius(robots[cid], params)} .09', rgba=vector(color))
        if visual_model == 'shaili':
            body[-1].set('rgba', '0 0 0 0')
            robot_visuals.attach(body, cid, color, robots[cid])
    ET.indent(root)
    return ET.tostring(root, encoding='unicode')
