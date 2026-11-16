#!/usr/bin/env python3
"""Convert a local, metric, Z-up point cloud/mesh into a voxel MuJoCo scene."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def read_pcd(path):
    """Read ASCII or uncompressed binary PCD; compressed PCD needs conversion."""
    with path.open('rb') as stream:
        header = {}
        for _ in range(100):
            line = stream.readline().decode('ascii').strip()
            if not line or line.startswith('#'):
                continue
            key, *values = line.split()
            header[key.upper()] = values
            if key.upper() == 'DATA':
                break
        else:
            raise ValueError('PCD has no DATA header')
        fields = header.get('FIELDS', header.get('FIELD'))
        if not fields or not {'x', 'y', 'z'} <= set(fields):
            raise ValueError('PCD requires x, y, z fields')
        counts = list(map(int, header.get('COUNT', ['1'] * len(fields))))
        if header['DATA'] == ['ascii']:
            data = np.loadtxt(stream, ndmin=2)
            offsets = np.cumsum([0, *counts[:-1]])
            columns = {name: data[:, i] for name, i in zip(fields, offsets)}
        elif header['DATA'] == ['binary']:
            kinds = {'F': 'f', 'I': 'i', 'U': 'u'}
            dtype = np.dtype([(name, '<' + kinds[kind] + size, (count,))
                              for name, kind, size, count in
                              zip(fields, header['TYPE'], header['SIZE'], counts)])
            npoints = int(header.get('POINTS', [str(int(header['WIDTH'][0]) * int(header.get('HEIGHT', ['1'])[0]))])[0])
            data = np.frombuffer(stream.read(), dtype=dtype, count=npoints)
            columns = {name: data[name][:, 0] for name in fields}
        else:
            raise ValueError('Compressed PCD is not supported; export it as PLY or uncompressed PCD')
    return np.column_stack([columns[key] for key in ('x', 'y', 'z')]), None


def read_geometry(path):
    if path.suffix.lower() == '.npz':
        with np.load(path, allow_pickle=False) as data:
            return data['points'].copy(), data['colors'].copy() if 'colors' in data else None
    if path.suffix.lower() == '.pcd':
        return read_pcd(path)
    import trimesh
    geometry = trimesh.load(path, process=False)
    if isinstance(geometry, trimesh.Scene):
        geometry = geometry.to_geometry()
    if isinstance(geometry, trimesh.Trimesh):
        # Surface sampling fills broad faces that a vertices-only import would miss.
        points, faces = trimesh.sample.sample_surface(geometry, 100_000, seed=7)
        colors = np.asarray(geometry.visual.face_colors)[faces, :3]
        return points, colors
    if not hasattr(geometry, 'vertices'):
        raise ValueError('Input has no point or mesh geometry')
    colors = getattr(geometry, 'colors', None)
    return np.asarray(geometry.vertices), colors


def build_scene(points, colors, output, *, voxel=.25, crop=(-8., 8., -8., 8.),
                ground_z=0., origin=(0., 0., 0.), max_voxels=12_000, source=None):
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('points must have shape (N, 3)')
    if not np.isfinite(voxel) or voxel <= 0 or not np.isfinite(ground_z):
        raise ValueError('voxel must be positive and ground_z finite')
    if not np.isfinite(origin).all() or not np.isfinite(crop).all():
        raise ValueError('origin and crop must be finite')
    xmin, xmax, ymin, ymax = crop
    if xmax <= xmin or ymax <= ymin:
        raise ValueError('crop bounds must be increasing')
    points = points - np.asarray(origin)
    valid = np.isfinite(points).all(axis=1)
    valid &= ((points[:, 0] >= xmin) & (points[:, 0] <= xmax)
              & (points[:, 1] >= ymin) & (points[:, 1] <= ymax))
    points = points[valid]
    if not len(points):
        raise ValueError('No finite points remain inside crop')
    if colors is not None:
        colors = np.asarray(colors)[valid, :3].astype(float)
        if not np.isfinite(colors).all():
            raise ValueError('colors must be finite')
        if colors.max(initial=0) > 1:
            colors /= 255.
        colors = np.clip(colors, 0, 1)
    else:
        colors = np.tile([.65, .55, .43], (len(points), 1))
    points[:, 2] -= ground_z
    keep = (points[:, 2] > .12) & (points[:, 2] < 5.)
    points, colors = points[keep], colors[keep]
    indices, inverse = np.unique(np.floor(points / voxel).astype(np.int64), axis=0, return_inverse=True)
    if not len(indices):
        raise ValueError('No points remain above the ground filter; check ground_z and units')
    if len(indices) > max_voxels:
        raise ValueError(f'{len(indices)} voxels exceed limit {max_voxels}; use a smaller crop or larger voxel')
    count = np.bincount(inverse)
    mean_colors = np.column_stack([np.bincount(inverse, weights=colors[:, k]) / count for k in range(3)])
    root = ET.Element('mujoco', model='Imported sampled geometry - simplified collision voxels')
    ET.SubElement(root, 'option', timestep='.005', gravity='0 0 -9.81')
    visual = ET.SubElement(root, 'visual')
    ET.SubElement(visual, 'global', offwidth='1280', offheight='960')
    ET.SubElement(root, 'statistic', center=f'{(xmin+xmax)/2} {(ymin+ymax)/2} 1',
                  extent=str(max(xmax-xmin, ymax-ymin) / 2))
    world = ET.SubElement(root, 'worldbody')
    ET.SubElement(world, 'light', pos=f'{(xmin+xmax)/2} {(ymin+ymax)/2} 10', dir='0 0 -1')
    ET.SubElement(world, 'geom', name='assumed_flat_ground', type='plane', size='0 0 .1', rgba='.72 .72 .68 1')
    for i, (cell, rgb) in enumerate(zip(indices, mean_colors)):
        centre = (cell + .5) * voxel
        ET.SubElement(world, 'geom', name=f'observed_voxel_{i}', type='box',
                      pos=' '.join(f'{x:.6g}' for x in centre),
                      size=' '.join([f'{voxel/2:.6g}'] * 3),
                      rgba=' '.join(f'{x:.4f}' for x in [*rgb, 1]))
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(root)
    ET.ElementTree(root).write(output, encoding='unicode', xml_declaration=True)
    metadata = {'source': str(source) if source else 'caller supplied points',
                'voxel_m': voxel, 'retained_points': len(points), 'voxels': len(indices),
                'crop_local_xy': list(crop), 'origin_subtracted': list(origin),
                'ground_z_subtracted': ground_z, 'retained_height_m': [.12, 5.],
                'geometry': 'observed surface voxels, not a watertight reconstruction',
                'ground': 'assumed flat plane; unobserved space is not validated free space',
                'robots': 'none; place robots only after inspecting walkable space'}
    if source:
        digest = hashlib.sha256()
        with Path(source).open('rb') as stream:
            for block in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(block)
        metadata['source_sha256'] = digest.hexdigest()
    output.with_suffix('.json').write_text(json.dumps(metadata, indent=2) + '\n')
    return metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--out', type=Path, default=Path('scenes/generated/campus.xml'))
    parser.add_argument('--voxel', type=float, default=.25)
    parser.add_argument('--crop', type=float, nargs=4, default=[-8, 8, -8, 8], metavar=('XMIN','XMAX','YMIN','YMAX'))
    parser.add_argument('--origin', type=float, nargs=3, default=[0, 0, 0])
    parser.add_argument('--ground-z', type=float, default=0.)
    args = parser.parse_args()
    points, colors = read_geometry(args.source)
    info = build_scene(points, colors, args.out, voxel=args.voxel, crop=args.crop,
                       ground_z=args.ground_z, origin=args.origin, source=args.source)
    print(json.dumps(info, indent=2))
    print(f'Scene: {args.out}')


if __name__ == '__main__':
    main()
