"""Three-car scene construction using the shared scenario geometry."""
from __future__ import annotations

from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[1] / 'vendor/coord_stack'
for directory in (REPO, REPO / 'ros2_ws/src/coord_ros'):
    if str(directory) not in sys.path:
        sys.path.insert(0, str(directory))

from fastsim.scenarios import load_scenario

SCENES = ('corridor', 'intersection', 'hard_brake', 'delay_window')
COLORS = ((.12, .52, .85, 1), (.97, .60, .12, 1), (.28, .72, .38, 1))


def definition(name):
    if name not in SCENES:
        raise ValueError(f'Unknown scene {name!r}; choose from {SCENES}')
    path = ROOT / 'scenarios' / f'{name}.yaml'
    return load_scenario(str(path)), yaml.safe_load(path.read_text())


def vector(values):
    return ' '.join(f'{float(x):.7g}' for x in values)


def build_model_xml(scenario, extra, params, visual_model='shaili'):
    root = ET.Element('mujoco', model=f'Three-car {scenario.name} - synthetic test map')
    ET.SubElement(root, 'compiler', angle='radian')
    ET.SubElement(root, 'option', timestep='.005', gravity='0 0 -9.81')
    visual = ET.SubElement(root, 'visual')
    ET.SubElement(visual, 'global', offwidth='1280', offheight='960')
    ET.SubElement(visual, 'quality', shadowsize='2048')
    view = extra.get('view', {})
    ET.SubElement(root, 'statistic', center=vector(view.get('centre', [0, 0, 0])),
                  extent=str(view.get('extent', 8)))
    default = ET.SubElement(root, 'default')
    ET.SubElement(default, 'geom', friction='.8 .02 .002')
    decorative = ET.SubElement(default, 'default', {'class': 'decorative'})
    ET.SubElement(decorative, 'geom', contype='0', conaffinity='0', mass='0')
    asset = ET.SubElement(root, 'asset')
    ET.SubElement(asset, 'texture', name='sky', type='skybox', builtin='gradient',
                  rgb1='.35 .55 .75', rgb2='.85 .92 .98', width='256', height='1536')
    ET.SubElement(asset, 'texture', name='paving', type='2d', builtin='checker',
                  rgb1='.69 .68 .64', rgb2='.74 .73 .69', width='256', height='256')
    ET.SubElement(asset, 'material', name='paving', texture='paving', texrepeat='24 24')
    if visual_model == 'shaili':
        from urdf_visuals import add_assets
        add_assets(asset)
    elif visual_model != 'primitive':
        raise ValueError('visual_model must be shaili or primitive')
    world = ET.SubElement(root, 'worldbody')
    ET.SubElement(world, 'light', pos='-4 -4 12', dir='.3 .3 -1', diffuse='.85 .85 .85')
    ET.SubElement(world, 'light', pos='6 6 8', dir='-.3 -.3 -1', diffuse='.4 .4 .4', castshadow='false')
    ET.SubElement(world, 'geom', name='ground', type='plane', size='12 12 .1', material='paving')
    # The synthetic scenery stays outside all test routes.
    for i, (x, y) in enumerate(((-5, 4), (5, 4), (-5, -4), (5, -4))):
        ET.SubElement(world, 'geom', {'class': 'decorative'}, type='box',
                      pos=f'{x} {y} .6', size='1.3 .6 .6', rgba='.48 .24 .18 1')
    for pid, path in scenario.paths.items():
        for index, (start, end) in enumerate(zip(path.points[:-1], path.points[1:])):
            delta = end-start
            angle = np.arctan2(delta[1], delta[0])
            ET.SubElement(world, 'geom', {'class': 'decorative'}, type='box',
                          pos=vector([*(start+end)/2, .003]),
                          size=vector([np.linalg.norm(delta)/2, .48, .002]),
                          euler=f'0 0 {angle}', rgba='.36 .38 .39 1')
            ET.SubElement(world, 'geom', {'class': 'decorative'},
                          name=f'route_{pid}_{index}', type='capsule',
                          fromto=vector([*start, .012, *end, .012]), size='.018', rgba='.88 .86 .78 1')
    for rid, (x0, y0, x1, y1) in scenario.boxes.items():
        ET.SubElement(world, 'site', name=f'region_{rid}', type='box',
                      pos=vector([(x0+x1)/2, (y0+y1)/2, .015]),
                      size=vector([(x1-x0)/2, (y1-y0)/2, .01]), rgba='.15 .55 .85 .25')
    for region in scenario.regions:
        for pid in region.intervals:
            path = scenario.paths[pid]
            s_stop = region.s_stop(pid)
            point, yaw = np.asarray(path.pos(s_stop)), path.heading(s_stop)
            normal = .4 * np.array([-np.sin(yaw), np.cos(yaw)])
            ET.SubElement(world, 'geom', {'class': 'decorative'}, type='capsule',
                          fromto=vector([*(point-normal), .025, *(point+normal), .025]),
                          size='.02', rgba='.90 .40 .30 1')
    for index, (x0, y0, x1, y1) in enumerate(extra.get('obstacles', [])):
        ET.SubElement(world, 'geom', name=f'obstacle_{index}', type='box',
                      pos=vector([(x0+x1)/2, (y0+y1)/2, .35]),
                      size=vector([(x1-x0)/2, (y1-y0)/2, .35]), rgba='.57 .25 .19 1')
    actuator = ET.SubElement(root, 'actuator')
    mass = 6.
    for spec, color in zip(scenario.cars, COLORS):
        cid = spec.id
        body = ET.SubElement(world, 'body', name=f'car{cid}', pos='0 0 .13')
        ET.SubElement(body, 'inertial', pos='0 0 0', mass=str(mass), diaginertia='.1 .1 .12')
        for axis, direction in (('x', '1 0 0'), ('y', '0 1 0'), ('yaw', '0 0 1')):
            ET.SubElement(body, 'joint', name=f'car{cid}_{axis}', type='hinge' if axis=='yaw' else 'slide', axis=direction)
            force = 1. if axis=='yaw' else mass * min(params.vehicle.a_max, params.vehicle.a_brake)
            ET.SubElement(actuator, 'velocity', name=f'car{cid}_{axis}', joint=f'car{cid}_{axis}',
                          kv='2.4' if axis=='yaw' else '120',
                          ctrlrange='-1 1' if axis=='yaw' else vector([-params.vehicle.v_max, params.vehicle.v_max]),
                          forcerange=vector([-force, force]))
        ET.SubElement(body, 'geom', name=f'car{cid}_collision', type='cylinder',
                      size=f'{params.vehicle.radius} .09',
                      rgba='0 0 0 0' if visual_model=='shaili' else vector(color))
        if visual_model == 'shaili':
            from urdf_visuals import attach
            attach(body, cid, color)
            continue
        ET.SubElement(body, 'geom', {'class': 'decorative'}, type='box', pos='0 0 .105', size='.15 .115 .025', rgba=vector(color))
        ET.SubElement(body, 'geom', {'class': 'decorative'}, type='box', pos='0 0 .16', size='.09 .09 .035', rgba='.12 .16 .20 1')
        ET.SubElement(body, 'geom', {'class': 'decorative'}, type='cylinder', pos='.096 0 .21', size='.035 .02', rgba='.08 .08 .09 1')
        for x in (-.115, .115):
            for y in (-.13, .13):
                ET.SubElement(body, 'geom', {'class': 'decorative'}, type='cylinder',
                              pos=f'{x} {y} -.045', euler=f'{np.pi/2} 0 0', size='.05 .022', rgba='.08 .09 .1 1')
        ET.SubElement(body, 'geom', {'class': 'decorative'}, type='sphere', pos='.185 0 .025', size='.018', rgba='1 1 .8 1')
    ET.indent(root)
    return ET.tostring(root, encoding='unicode')
