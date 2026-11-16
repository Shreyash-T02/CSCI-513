"""Detect individual trees in the LiDAR and write them as MuJoCo bodies.

    python make_trees.py lidar_labeled.npz usc_osm.txt <out_dir>
        ->  <out_dir>/usc_trees.xml, <out_dir>/trees.csv, ./lidar_structures.txt (for build_usc.py)

Method: canopy height model (0.5 m, max height of non-ground, non-building returns) -> Gaussian smoothing ->
local maxima as tree tops -> watershed crowns. Crowns lower than 4 m or smaller than ~1.1 m radius are dropped
(cars, lamp posts, hedges), as are cells within 1 m of a building wall (footprint misalignment).
Each tree = trunk cylinder (collides, geom group 0, so lidars see it) + canopy ellipsoid (visual only, group 2).
Trunks that land on a drivable road are moved to the nearest spot off the road (<= 4 m) or dropped.

Also finds solid structures that OpenStreetMap is missing: flat (roof-like, height std < 0.25 m per 1 m cell),
>= 40 m2 and >= 6 m tall. They're written to lidar_structures.txt in the usc_osm.txt "B|" format so
build_usc.py adds them as buildings; tree tops on them are discarded.
"""
import csv
import sys

import numpy as np
import shapely
from scipy import ndimage as ndi
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union
from skimage.feature import peak_local_max
from skimage.segmentation import watershed

NPZ, OSM, OUT = sys.argv[1:4]
RES = 0.5
MIN_H, MIN_R = 4.0, 1.1
LAT0 = 34.0216
KX = np.cos(np.radians(LAT0)) * 111320
CLIP = box((-118.2915 + 118.2855) * KX, (34.0175 - LAT0) * 110574, (-118.2795 + 118.2855) * KX, (34.0258 - LAT0) * 110574)

D = np.load(NPZ)
xyz, lab = D["xyz"], D["label"]
veg = xyz[(lab == 3) & (xyz[:, 2] >= 1.0)]
x0, y0 = CLIP.bounds[0], CLIP.bounds[1]
nx, ny = int((CLIP.bounds[2] - x0) / RES) + 1, int((CLIP.bounds[3] - y0) / RES) + 1
ix = np.clip(((veg[:, 0] - x0) / RES).astype(int), 0, nx - 1)
iy = np.clip(((veg[:, 1] - y0) / RES).astype(int), 0, ny - 1)
chm = np.zeros((nx, ny), np.float32)
np.maximum.at(chm, (ix, iy), veg[:, 2])
chm = ndi.grey_closing(chm, size=3)            # fill small gaps between returns
chm_s = ndi.gaussian_filter(chm, 1.2)

pts = lambda s: [tuple(float(v) for v in p.split(",")) for p in s.split()]
rows = [l.rstrip("\n").split("|") for l in open(OSM) if l.strip() and not l.startswith("#")]
blds = unary_union([shapely.make_valid(Polygon(pts(r[3]))) for r in rows if r[0] == "B"])
ROADS = {"primary", "secondary", "tertiary", "residential", "unclassified", "trunk", "primary_link", "secondary_link", "service"}
roads = unary_union([LineString(pts(r[3])).buffer(float(r[2]) / 2) for r in rows if r[0] == "H" and r[1] in ROADS])

# mask out cells inside / within 1 m of buildings
from matplotlib.path import Path
gx, gy = np.meshgrid(x0 + (np.arange(nx) + 0.5) * RES, y0 + (np.arange(ny) + 0.5) * RES, indexing="ij")
near_b = np.zeros((nx, ny), bool)
cells = np.stack([gx.ravel(), gy.ravel()], 1)
for g in getattr(blds.buffer(1.0), "geoms", [blds.buffer(1.0)]):
    bx0, by0, bx1, by1 = g.bounds
    sel = np.where((cells[:, 0] >= bx0) & (cells[:, 0] <= bx1) & (cells[:, 1] >= by0) & (cells[:, 1] <= by1))[0]
    if len(sel):
        inside = Path(np.array(g.exterior.coords)).contains_points(cells[sel])
        near_b.ravel()[sel[inside]] = True
mask = (chm_s > 2.0) & ~near_b

# ---- unmapped flat structures (roof-like returns outside OSM footprints)
import pandas as pd
v2 = xyz[(lab == 3) & (xyz[:, 2] >= 2.5)]
R1 = 1.0
n1x, n1y = int((CLIP.bounds[2] - x0) / R1) + 1, int((CLIP.bounds[3] - y0) / R1) + 1
k1 = np.clip(((v2[:, 0] - x0) / R1).astype(int), 0, n1x - 1) * n1y + np.clip(((v2[:, 1] - y0) / R1).astype(int), 0, n1y - 1)
agg = pd.DataFrame({"k": k1, "z": v2[:, 2]}).groupby("k").z.agg(["std", "count", "max"])
std1 = np.full(n1x * n1y, np.nan); cnt1 = np.zeros(n1x * n1y); mx1 = np.zeros(n1x * n1y)
std1[agg.index], cnt1[agg.index], mx1[agg.index] = agg["std"].values, agg["count"].values, agg["max"].values
std1, cnt1, mx1 = std1.reshape(n1x, n1y), cnt1.reshape(n1x, n1y), mx1.reshape(n1x, n1y)
flat = (cnt1 >= 4) & (std1 < 0.25) & (mx1 > 3.0)
flat = ndi.binary_closing(ndi.binary_opening(flat, iterations=2), iterations=2)
lbl1, nl = ndi.label(flat)
struct_mask = np.zeros_like(flat)
structures = []
for c in range(1, nl + 1):
    m = lbl1 == c
    hgt = float(np.percentile(mx1[m], 90))
    if m.sum() < 40 or hgt < 6.0:
        continue
    cells = [box(x0 + i * R1, y0 + j * R1, x0 + (i + 1) * R1, y0 + (j + 1) * R1) for i, j in np.argwhere(m)]
    poly = unary_union(cells).buffer(0.3).buffer(-0.3).simplify(0.6)
    if poly.geom_type != "Polygon":
        poly = max(poly.geoms, key=lambda g: g.area)
    structures.append((poly, hgt))
    struct_mask |= ndi.binary_dilation(m, iterations=2)
with open("lidar_structures.txt", "w") as f:
    for k, (poly, hgt) in enumerate(structures, 1):
        ring = " ".join(f"{x:.1f},{y:.1f}" for x, y in list(poly.exterior.coords)[:-1])
        f.write(f"B|Unmapped structure S{k} (LiDAR)|{hgt:.0f}|{ring}\n")
# map 1 m structure mask onto the 0.5 m CHM grid
sm = struct_mask[np.clip((np.arange(nx) * RES / R1).astype(int), 0, n1x - 1)][:, np.clip((np.arange(ny) * RES / R1).astype(int), 0, n1y - 1)]
mask &= ~sm

tops = peak_local_max(np.where(mask, chm_s, 0), min_distance=int(2.0 / RES), threshold_abs=MIN_H, exclude_border=False)
markers = np.zeros((nx, ny), np.int32)
markers[tuple(tops.T)] = np.arange(1, len(tops) + 1)
seg = watershed(-chm_s, markers, mask=mask)
areas = np.bincount(seg.ravel(), minlength=len(tops) + 1) * RES * RES

trees, moved, dropped = [], 0, 0
for k, (i, j) in enumerate(tops, start=1):
    h = float(chm[i, j])
    r = float(np.sqrt(areas[k] / np.pi))
    if h < MIN_H or r < MIN_R or h > 40.0:
        continue
    r = min(r, 0.55 * h, 9.0)
    p = Point(x0 + (i + 0.5) * RES, y0 + (j + 0.5) * RES)
    if roads.contains(p):
        q = shapely.ops.nearest_points(roads.boundary, p)[0]
        if q.distance(p) > 4.0:
            dropped += 1
            continue
        v = np.array([q.x - p.x, q.y - p.y])
        v = v / (np.linalg.norm(v) + 1e-9)
        p = Point(q.x + 0.4 * v[0], q.y + 0.4 * v[1])
        moved += 1
    if not CLIP.contains(p) or blds.contains(p):
        continue
    trees.append((round(p.x, 2), round(p.y, 2), round(h, 1), round(r, 2)))

rng = np.random.default_rng(0)
greens = ["0.24 0.45 0.20", "0.30 0.52 0.24", "0.20 0.40 0.18", "0.35 0.55 0.26", "0.27 0.48 0.30"]
body = []
for n, (x, y, h, r) in enumerate(trees):
    crown = min(0.6 * h, 2.2 * r + 1.0)          # crown depth
    cz = h - crown / 2
    trunk_top = max(h - crown * 0.75, 1.0)
    tr = float(np.clip(0.06 + 0.012 * h + 0.03 * r, 0.12, 0.45))
    body.append(
        f'    <body name="tree_{n}" pos="{x} {y} 0">'
        f'<geom name="tree_{n}_trunk" class="tree_trunk" size="{tr:.2f} {trunk_top / 2:.2f}" pos="0 0 {trunk_top / 2:.2f}"/>'
        f'<geom class="tree_canopy" size="{r:.2f} {r:.2f} {crown / 2:.2f}" pos="0 0 {cz:.2f}" rgba="{greens[rng.integers(len(greens))]} 1"/>'
        f'</body>')

with open(f"{OUT}/usc_trees.xml", "w") as f:
    f.write(f"""<!--
  {len(trees)} trees detected in the USGS 3DEP 2023 LiDAR (canopy height model + watershed crowns), list in trees.csv.
  Trunk = collidable cylinder (group 0: cars and lidars hit it). Canopy = visual-only ellipsoid (group 2).
  Heights/crown sizes are measured; trunk radius is estimated from them. Include in a scene with <include file="usc_trees.xml"/>.
-->
<mujoco model="usc_trees">
  <default>
    <default class="tree_trunk">
      <geom type="cylinder" rgba="0.36 0.26 0.18 1" group="0" density="0" contype="1" conaffinity="1"/>
    </default>
    <default class="tree_canopy">
      <geom type="ellipsoid" group="2" contype="0" conaffinity="0" density="0"/>
    </default>
  </default>
  <worldbody>
{chr(10).join(body)}
  </worldbody>
</mujoco>
""")
with open(f"{OUT}/trees.csv", "w") as f:
    f.write("id,x_m,y_m,height_m,crown_radius_m\n")
    f.writelines(f"tree_{n},{x},{y},{h},{r}\n" for n, (x, y, h, r) in enumerate(trees))
hs = np.array([t[2] for t in trees])
print(f"unmapped structures added: {len(structures)}")
print(f"tree tops {len(tops)} -> {len(trees)} trees (moved off road {moved}, dropped {dropped}); "
      f"height median {np.median(hs):.1f} m, max {hs.max():.1f} m")
