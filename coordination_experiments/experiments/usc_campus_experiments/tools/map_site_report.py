#!/usr/bin/env python3
"""Draw a review atlas from supplied map features, without generating scenery."""
from pathlib import Path
import csv
import json
import os
import sys

ROOT = Path(__file__).resolve().parents[1]
cache = ROOT / 'results/map_sites/.matplotlib'
cache.mkdir(parents=True, exist_ok=True)
os.environ.setdefault('MPLCONFIGDIR', str(cache))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
import numpy as np

sys.path.insert(0, str(ROOT))
import run
from campus.map_sites import roads, sites, site_report
from campus.cloud import read_ply

OUT = ROOT / 'results/map_sites'
OUT.mkdir(parents=True, exist_ok=True)
polygons = []
for file in ('usc_osm.txt', 'lidar_structures.txt'):
    for text in (ROOT / 'assets/map/source' / file).read_text().splitlines():
        fields = text.split('|')
        if fields[0] == 'B':
            polygons.append(np.array([list(map(float, p.split(','))) for p in fields[3].split()]))
buildings = list(csv.DictReader((ROOT / 'assets/map/usc_buildings.csv').open()))
trees = list(csv.DictReader((ROOT / 'assets/map/trees.csv').open()))
all_roads = roads()
cloud = read_ply()
fig, axes = plt.subplots(2, 2, figsize=(15, 13), layout='constrained')
for ax, (name, site) in zip(axes.flat, sites().items()):
    x, y, _ = site['center']
    half = 38 if name != 'corridor_candidate' else 32
    ax.set_facecolor('#e9e7de')
    selected = (abs(cloud['x']-x) < half) & (abs(cloud['y']-y) < half) & (cloud['z'] > 1.)
    pc = cloud[selected]
    ax.scatter(pc['x'], pc['y'], c=pc['z'], cmap='viridis', s=1, alpha=.35, vmin=0, vmax=40, zorder=1)
    ribbons = []
    for road in all_roads:
        points = np.asarray(road['points'])
        for a, b in zip(points, points[1:]):
            delta = b-a
            length = np.linalg.norm(delta)
            if length < 1e-9:
                continue
            n = np.array([-delta[1], delta[0]]) / length * road['model_width_m']/2
            ribbons.append([a+n, b+n, b-n, a-n])
    ax.add_collection(PolyCollection(ribbons, facecolor='#cccccc', edgecolor='none', zorder=2))
    ax.add_collection(PolyCollection(polygons, facecolor='#b77b65', edgecolor='#7f5140', linewidth=.4, zorder=3))
    for road_id in site['road_indices']:
        road = all_roads[road_id]
        p = np.asarray(road['points'])
        ax.plot(p[:, 0], p[:, 1], color='#145c9e', lw=1.7, zorder=4)
    for b in buildings:
        bx, by = float(b['x_m']), float(b['y_m'])
        if abs(bx-x) < half and abs(by-y) < half:
            label = b['code'] or b['name'][:22] or b['id']
            ax.text(bx, by, label, fontsize=8, ha='center', va='center', zorder=5,
                    bbox={'facecolor':'white', 'alpha':.8, 'edgecolor':'none', 'pad':1.5})
    local_trees = [t for t in trees if abs(float(t['x_m'])-x)<half and abs(float(t['y_m'])-y)<half]
    ax.scatter([float(t['x_m']) for t in local_trees], [float(t['y_m']) for t in local_trees],
               s=9, color='#307536', zorder=5)
    ax.scatter([x], [y], marker='x', color='#bd1827', s=65, zorder=6)
    title = site['label']
    if name == 'corridor_candidate':
        title += '\nREVIEW ONLY: single-lane suitability unverified'
    elif name == 'intersection':
        title += '\nIntersection + delayed requests'
    ax.set_title(title, fontsize=11)
    ax.set_xlim(x-half, x+half); ax.set_ylim(y-half, y+half)
    ax.set_aspect('equal'); ax.set_xlabel('Map x (metres east)'); ax.set_ylabel('Map y (metres north)')
    ax.text(.01, .01, 'Source road rows: '+', '.join(str(all_roads[i]['source_line']) for i in site['road_indices']),
            transform=ax.transAxes, fontsize=8, bbox={'facecolor':'white','alpha':.9,'edgecolor':'none'})
fig.suptitle('Existing USC map locations — no added roads or walls\nBlue: supplied centerlines; brown: supplied footprints; dots: LiDAR / mapped trunks', fontsize=14)
fig.savefig(OUT / 'site_atlas.png', dpi=160)
plt.close(fig)
(OUT / 'sites.json').write_text(json.dumps({name:site_report(name) for name in sites()}, indent=2)+'\n')
print(OUT / 'site_atlas.png')
