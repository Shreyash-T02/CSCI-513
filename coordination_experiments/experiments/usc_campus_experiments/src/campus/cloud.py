"""Inspect the shipped PLY/LAZ and crop a PLY without extra point-cloud libraries."""
from pathlib import Path
import struct

import numpy as np
from .map_profiles import scale_for

ROOT = Path(__file__).resolve().parents[2]
PLY = ROOT / 'data/pointcloud/usc_pointcloud_1m.ply'
LAZ = ROOT / 'data/pointcloud/usc_pointcloud.laz'
DTYPE = np.dtype([(k, '<f4') for k in ('x', 'y', 'z')] +
                 [(k, 'u1') for k in ('red', 'green', 'blue', 'label')] + [('intensity', '<u2')])


def read_ply(path=PLY):
    lines = []
    with Path(path).open('rb') as stream:
        for _ in range(100):
            line = stream.readline()
            lines.append(line.decode('ascii').strip())
            if line == b'end_header\n':
                offset = stream.tell()
                break
        else:
            raise ValueError('Missing bounded PLY header')
    expected = ['property float x', 'property float y', 'property float z',
                'property uchar red', 'property uchar green', 'property uchar blue',
                'property uchar label', 'property ushort intensity']
    if 'format binary_little_endian 1.0' not in lines or [s for s in lines if s.startswith('property ')] != expected:
        raise ValueError('Unsupported PLY format/property layout')
    count = int(next(s.split()[-1] for s in lines if s.startswith('element vertex ')))
    if Path(path).stat().st_size != offset + count * DTYPE.itemsize:
        raise ValueError('PLY payload size does not match its header')
    return np.memmap(path, dtype=DTYPE, mode='r', offset=offset, shape=(count,))


def inspect(map_profile='full'):
    scale = scale_for(map_profile)
    pc = read_ply()
    labels, counts = np.unique(pc['label'], return_counts=True)
    with LAZ.open('rb') as stream:
        header = stream.read(227)
    if header[:4] != b'LASF':
        raise ValueError('Invalid LAS/LAZ signature')
    return {'map_profile': map_profile, 'source_to_simulation_scale': scale,
            'simulation_bounds': {axis: [float(pc[axis].min()) * scale, float(pc[axis].max()) * scale] for axis in ('x', 'y', 'z')},
            'raw_files_scaled': False, 'crop_bounds_frame': 'simulation metres for selected profile',
            'frame': 'map-local ENU metres; z is height above flattened ground',
            'ply': {'file': str(PLY.relative_to(ROOT)), 'points': len(pc),
                    'bounds': {axis: [float(pc[axis].min()), float(pc[axis].max())] for axis in ('x', 'y', 'z')},
                    'labels': {int(k): int(v) for k, v in zip(labels, counts)},
                    'label_meaning': {'0': 'ground', '1': 'low surface', '2': 'building',
                                      '3': 'vegetation/other', '4': 'water', '5': 'bridge'}},
            'laz': {'file': str(LAZ.relative_to(ROOT)), 'version': f'{header[24]}.{header[25]}',
                    'points': struct.unpack_from('<I', header, 107)[0],
                    'compressed': bool(header[104] & 128),
                    'note': 'Header inspected; LAZ decompression requires laspy with lazrs or an external viewer.'},
            'overlay': ('assets/map_scaled/usc_pointcloud_overlay_1to10.xml' if map_profile == 'scaled' else
                        'assets/map/usc_pointcloud_overlay.xml') + '; visual only, geom group 1'}


def crop(bounds, output, *, scale=1.):
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError('Cloud scale must be finite and positive')
    x0, y0, x1, y1 = np.asarray(bounds) / scale
    if not np.isfinite(bounds).all() or x0 >= x1 or y0 >= y1:
        raise ValueError('Crop bounds must be finite xmin ymin xmax ymax with positive area')
    pc = read_ply()
    selected = np.array(pc[(pc['x'] >= x0) & (pc['x'] <= x1) & (pc['y'] >= y0) & (pc['y'] <= y1)], copy=True)
    for axis in ('x', 'y', 'z'):
        selected[axis] *= scale
    output = Path(output)
    if output.resolve() in (PLY.resolve(), LAZ.resolve()):
        raise ValueError('Crop output must not overwrite a source cloud')
    output.parent.mkdir(parents=True, exist_ok=True)
    header = ('ply\nformat binary_little_endian 1.0\ncomment Crop in USC map-local ENU metres\n'
              f'element vertex {len(selected)}\nproperty float x\nproperty float y\nproperty float z\n'
              'property uchar red\nproperty uchar green\nproperty uchar blue\nproperty uchar label\n'
              'property ushort intensity\nend_header\n')
    with output.open('wb') as stream:
        stream.write(header.encode('ascii'))
        selected.tofile(stream)
    return {'points': len(selected), 'file': str(output), 'bounds': list(bounds), 'source_to_simulation_scale': scale}
