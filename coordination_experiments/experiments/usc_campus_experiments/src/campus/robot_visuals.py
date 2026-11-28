"""Load local robot chassis visuals at zero joint angles, without requiring ROS.

`config/robots.yaml` lists the robot descriptions and the fleets that assign one of
them to each car. Only visuals and the declared footprint radius are imported; URDF
inertia, steering and drive type are not, so every car keeps the same planar plant.
"""
from functools import lru_cache
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
CATALOG = ROOT / 'config/robots.yaml'


@lru_cache(maxsize=1)
def catalog():
    data = yaml.safe_load(CATALOG.read_text())
    for name, spec in data['robots'].items():
        if spec['footprint_radius'] is not None and not 0 < float(spec['footprint_radius']) < 1:
            raise ValueError(f'{name}: footprint_radius must be null or in (0, 1) m')
    for name, members in data['fleets'].items():
        unknown = set(members) - set(data['robots'])
        if len(members) != 3 or unknown:
            raise ValueError(f'Fleet {name} must name three known robots; unknown: {sorted(unknown)}')
    return data


def robot(name):
    robots = catalog()['robots']
    if name not in robots:
        raise ValueError(f'Unknown robot: {name}')
    return robots[name]


def fleet(name):
    fleets = catalog()['fleets']
    if name not in fleets:
        raise ValueError(f'Unknown fleet: {name}; choose from {sorted(fleets)}')
    return list(fleets[name])


def radius(name, params):
    value = robot(name)['footprint_radius']
    return params.vehicle.radius if value is None else float(value)


def fleet_names():
    return tuple(catalog()['fleets'])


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


def material_colors(source, spec, root):
    materials = {}
    defined = list(root.findall('material'))
    if spec.get('materials'):
        defined = ET.parse(source / spec['materials']).getroot().findall('material') + defined
    for material in defined:
        color = material.find('color')
        if color is not None:
            materials.setdefault(material.get('name'), [float(x) for x in color.get('rgba').split()])
    return materials


def primitive(geometry):
    """MuJoCo type and size for a URDF box/cylinder/sphere visual, else None."""
    for kind in ('box', 'cylinder', 'sphere'):
        shape = geometry.find(kind)
        if shape is None:
            continue
        if kind == 'box':
            return kind, [float(x) / 2 for x in shape.get('size').split()]
        if kind == 'cylinder':
            return kind, [float(shape.get('radius')), float(shape.get('length')) / 2]
        return kind, [float(shape.get('radius'))]
    return None


@lru_cache(maxsize=None)
def visuals(name='jetacker', reduced=True):
    """Read literal URDF links/joints from the robot's chassis file at zero joint angles.

    The chosen chassis files contain numeric visual/ancestor origins; Xacro-only
    descriptions are read from their `flat_urdf` (tools/flatten_robot_urdfs.py).
    Inertia is deliberately not evaluated or used by this visual-only importer.
    With `reduced`, a display copy in the robot's `visual_meshes` folder replaces
    a source mesh of the same relative path (tools/reduce_robot_meshes.py).
    """
    spec = robot(name)
    source = (ROOT / spec['source']).resolve()
    display = (ROOT / spec['visual_meshes']).resolve() if reduced and spec.get('visual_meshes') else None
    root = ET.parse(ROOT / spec['flat_urdf'] if spec.get('flat_urdf') else source / spec['urdf']).getroot()
    materials = material_colors(source, spec, root)
    parents = {joint.find('child').get('link'): joint for joint in root.findall('joint')}
    transforms = {'base_footprint': np.eye(4)}

    def link_transform(link, ancestry=()):
        if link in transforms:
            return transforms[link]
        if link in ancestry or link not in parents:
            raise ValueError(f'Invalid URDF ancestry at {link}')
        joint = parents[link]
        parent = joint.find('parent').get('link')
        transforms[link] = link_transform(parent, (*ancestry, link)) @ origin(joint.find('origin'))
        return transforms[link]

    prefix = f"package://{spec['package']}/"
    result = []
    for link in root.findall('link'):
        for index, visual in enumerate(link.findall('visual')):
            geometry = visual.find('geometry')
            mesh = geometry.find('mesh') if geometry is not None else None
            if mesh is None:
                shape = primitive(geometry) if geometry is not None else None
                if shape is None:
                    raise ValueError(f'{name}: expected a mesh, box, cylinder or sphere visual')
                shape = {'type': shape[0], 'size': shape[1]}
            else:
                filename = mesh.get('filename')
                if not filename.startswith(prefix):
                    raise ValueError(f'Unexpected mesh package: {filename}')
                path = (source / filename[len(prefix):]).resolve()
                if not path.is_relative_to(source) or not path.is_file():
                    raise ValueError(f'Missing or invalid mesh: {path}')
                if display is not None and (display / path.relative_to(source)).is_file():
                    path = display / path.relative_to(source)
                shape = {'type': 'mesh', 'file': str(path), 'scale': mesh.get('scale', '1 1 1')}
            transform = link_transform(link.get('name')) @ origin(visual.find('origin'))
            material = visual.find('material')
            color = [.5, .5, .5, 1]
            if material is not None:
                inline = material.find('color')
                color = ([float(x) for x in inline.get('rgba').split()] if inline is not None
                         else materials.get(material.get('name'), color))
            result.append({'name': f"{spec['geom_prefix']}_{link.get('name')}_{index}", 'link': link.get('name'),
                           **shape, 'transform': transform, 'rgba': color})
    return result


def local_vertices(visual):
    """Visual points in the visual's own frame; primitives use their bounding-box corners."""
    if visual['type'] == 'mesh':
        return stl_vertices(visual['file']) * [float(x) for x in visual['scale'].split()]
    size = visual['size']
    half = {'box': size, 'cylinder': [size[0], size[0], size[1]], 'sphere': size * 3}[visual['type']]
    return np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * half


def stl_vertices(path):
    data = Path(path).read_bytes()
    count = struct.unpack_from('<I', data, 80)[0] if len(data) >= 84 else 0
    if len(data) == 84 + 50 * count:
        rows = np.frombuffer(data, dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]),
                             count=count, offset=84)
        return rows['v'].reshape(-1, 3).astype(float)
    return np.asarray([[float(x) for x in line.split()[1:4]]
                       for line in data.decode().splitlines() if line.strip().startswith('vertex')])


@lru_cache(maxsize=None)
def mesh_extent(name):
    """Largest horizontal distance (m) from base_footprint to any source visual vertex."""
    extent = 0.
    for visual in visuals(name, reduced=False):
        world = local_vertices(visual) @ visual['transform'][:3, :3].T + visual['transform'][:3, 3]
        extent = max(extent, float(np.max(np.linalg.norm(world[:, :2], axis=1))))
    return extent


def add_assets(asset, names=('jetacker',)):
    for name in dict.fromkeys(names):
        for visual in visuals(name):
            if visual['type'] == 'mesh':
                ET.SubElement(asset, 'mesh', name=visual['name'], file=visual['file'], scale=visual['scale'])


def attach(body, cid, color, name='jetacker', *, body_height=.13):
    accent = robot(name)['accent_link']
    for visual in visuals(name):
        transform = visual['transform']
        position = transform[:3, 3] - [0, 0, body_height]
        quaternion = np.zeros(4)
        mujoco.mju_mat2Quat(quaternion, transform[:3, :3].flatten())
        rgba = color if visual['link'] == accent else visual['rgba']
        shape = ({'mesh': visual['name']} if visual['type'] == 'mesh'
                 else {'size': ' '.join(map(str, visual['size']))})
        ET.SubElement(body, 'geom', name=f"car{cid}_{visual['name']}", type=visual['type'],
                      **shape, pos=' '.join(map(str, position)),
                      quat=' '.join(map(str, quaternion)), rgba=' '.join(map(str, rgba)),
                      contype='0', conaffinity='0', mass='0', group='4')
