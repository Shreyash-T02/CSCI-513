"""Load Shaili's local chassis visuals at zero joint angles, without requiring ROS."""
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

SOURCE = Path(__file__).resolve().parents[1] / 'usc_campus_experiments/assets/robot_shaili'
CHASSIS = SOURCE / 'urdf/jetacker.urdf.xacro'


def origin(element):
    transform = np.eye(4)
    if element is None:
        return transform
    try:
        xyz = np.asarray([float(x) for x in element.get('xyz', '0 0 0').split()])
        roll, pitch, yaw = (float(x) for x in element.get('rpy', '0 0 0').split())
    except ValueError as exc:
        raise ValueError('A visual transform contains unresolved Xacro; flatten it before importing') from exc
    if xyz.shape != (3,):
        raise ValueError('URDF xyz must contain three coordinates')
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    transform[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                         [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                         [-sp, cp*sr, cp*cr]]
    transform[:3, 3] = xyz
    return transform


@lru_cache(maxsize=1)
def visuals():
    """Read literal URDF links/joints from the chassis Xacro, using a zero pan angle.

    The chosen chassis file contains numeric visual/ancestor origins. Its inertia
    macros are deliberately not evaluated or used by this visual-only importer.
    """
    root = ET.parse(CHASSIS).getroot()
    materials = {}
    for material in ET.parse(SOURCE / 'urdf/materials.xacro').getroot().findall('material'):
        color = material.find('color')
        if color is not None:
            materials[material.get('name')] = [float(x) for x in color.get('rgba').split()]
    parents = {joint.find('child').get('link'): joint for joint in root.findall('joint')}
    transforms = {'base_footprint': np.eye(4)}

    def link_transform(name, ancestry=()):
        if name in transforms:
            return transforms[name]
        if name in ancestry or name not in parents:
            raise ValueError(f'Invalid URDF ancestry at {name}')
        joint = parents[name]
        parent = joint.find('parent').get('link')
        transforms[name] = link_transform(parent, (*ancestry, name)) @ origin(joint.find('origin'))
        return transforms[name]

    result = []
    for link in root.findall('link'):
        for index, visual in enumerate(link.findall('visual')):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                raise ValueError('Expected a mesh visual in the selected chassis')
            filename = mesh.get('filename')
            prefix = 'package://jetacker_description/'
            if not filename.startswith(prefix):
                raise ValueError(f'Unexpected mesh package: {filename}')
            path = (SOURCE / filename[len(prefix):]).resolve()
            if not path.is_relative_to(SOURCE.resolve()) or not path.is_file():
                raise ValueError(f'Missing or invalid mesh: {path}')
            transform = link_transform(link.get('name')) @ origin(visual.find('origin'))
            material = visual.find('material')
            color = materials.get(material.get('name'), [.5, .5, .5, 1]) if material is not None else [.5, .5, .5, 1]
            result.append({'name': f"shaili_{link.get('name')}_{index}", 'link': link.get('name'),
                           'file': str(path), 'scale': mesh.get('scale', '1 1 1'),
                           'transform': transform, 'rgba': color})
    return result


def add_assets(asset):
    for visual in visuals():
        ET.SubElement(asset, 'mesh', name=visual['name'], file=visual['file'], scale=visual['scale'])


def attach(body, cid, color, *, body_height=.13):
    for visual in visuals():
        transform = visual['transform']
        position = transform[:3, 3] - [0, 0, body_height]
        quaternion = np.zeros(4)
        mujoco.mju_mat2Quat(quaternion, transform[:3, :3].flatten())
        rgba = color if visual['link'] == 'back_shell_link' else visual['rgba']
        ET.SubElement(body, 'geom', name=f"car{cid}_{visual['name']}", type='mesh',
                      mesh=visual['name'], pos=' '.join(map(str, position)),
                      quat=' '.join(map(str, quaternion)), rgba=' '.join(map(str, rgba)),
                      contype='0', conaffinity='0', mass='0', group='1')
