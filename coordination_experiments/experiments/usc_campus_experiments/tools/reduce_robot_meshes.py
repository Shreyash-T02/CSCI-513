#!/usr/bin/env python3
"""Write display copies of oversized robot meshes by vertex clustering.

MuJoCo rejects STL files above 200,000 faces, and the MentorPi mecanum rollers
and the LIMO base exceed that. Source packages stay unchanged; reduced copies go to the robot's
`visual_meshes` folder (config/robots.yaml) under the same relative path, and the
importer prefers them. Footprint radii are measured on the original meshes.
"""
from pathlib import Path
import argparse
import json
import struct
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run  # noqa: F401  (puts src/ and vendor/ on sys.path)
from campus import robot_visuals

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--max-faces', type=int, default=20000)
args = parser.parse_args()


def cluster(vertices, faces, cell):
    keys, inverse = np.unique(np.round(vertices / cell).astype(np.int64), axis=0, return_inverse=True)
    inverse = inverse.reshape(-1)
    sums = np.zeros((len(keys), 3))
    np.add.at(sums, inverse, vertices)
    merged = sums / np.bincount(inverse)[:, None]
    tri = inverse[faces]
    keep = (tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])
    tri = tri[keep]
    _, first = np.unique(np.sort(tri, axis=1), axis=0, return_index=True)
    return merged, tri[np.sort(first)]


def write_stl(path, vertices, faces):
    tris = vertices[faces].astype(np.float32)
    normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    rows = np.zeros(len(faces), dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    rows['n'], rows['v'] = normals, tris
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b'reduced display copy; see tools/reduce_robot_meshes.py'.ljust(80, b' ')
                     + struct.pack('<I', len(faces)) + rows.tobytes())


report = []
done = set()
for name, spec in robot_visuals.catalog()['robots'].items():
    if not spec.get('visual_meshes'):
        continue
    source, target = ROOT / spec['source'], ROOT / spec['visual_meshes']
    for visual in robot_visuals.visuals(name, reduced=False):
        if visual['type'] != 'mesh' or visual['file'] in done:
            continue
        done.add(visual['file'])
        original = Path(visual['file'])
        corners = robot_visuals.stl_vertices(original)
        if len(corners) // 3 <= args.max_faces:
            continue
        vertices, inverse = np.unique(corners, axis=0, return_inverse=True)
        faces = inverse.reshape(-1, 3)
        cell = 2.5e-4
        reduced = cluster(vertices, faces, cell)
        while len(reduced[1]) > args.max_faces:
            cell *= 1.25
            reduced = cluster(vertices, faces, cell)
        out = target / original.relative_to(source)
        write_stl(out, *reduced)
        report.append({'source': str(original.relative_to(ROOT)), 'copy': str(out.relative_to(ROOT)),
                       'faces': [len(faces), len(reduced[1])],
                       'cell_mm': round(cell * float(visual['scale'].split()[0]) * 1e3, 3)})
print(json.dumps(report, indent=2))
