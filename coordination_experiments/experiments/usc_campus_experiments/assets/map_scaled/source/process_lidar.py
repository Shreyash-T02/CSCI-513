"""USGS 3DEP LiDAR (EPT tiles over campus) -> cleaned, ground-normalized point cloud in the map frame,
plus per-building roof heights for build_usc.py.

    python process_lidar.py usc_lidar_tiles.bin usc_lidar_tiles_d11.bin usc_osm.txt
        ->  usc_pointcloud.ply, lidar_heights.json, lidar_labeled.npz (used by make_trees.py)

Each *.bin = 4-byte header length + JSON header + concatenated LAZ tiles from
s3://usgs-lidar-public/CA_LosAngeles_1_B23 (EPSG:3857) over the campus bbox
(usc_lidar_tiles.bin: octree depth <= 10, usc_lidar_tiles_d11.bin: depth 11; together ~0.8 m spacing).
Needs: pip install "laspy[lazrs]" numpy scipy pandas matplotlib
"""
import io
import json
import struct
import sys

import laspy
import numpy as np
import pandas as pd
from matplotlib.path import Path
from scipy.interpolate import griddata
from scipy.ndimage import median_filter

TILES, OSM = sys.argv[1:-1], sys.argv[-1]
LAT0, LON0 = 34.0216, -118.2855
KX = np.cos(np.radians(LAT0)) * 111320

# 1. decode tiles, EPSG:3857 -> lon/lat -> map frame, clip to the campus bbox, drop noise (7, 18)
cols = {k: [] for k in ("X", "Y", "Z", "c", "i")}
for path in TILES:
    raw = open(path, "rb").read()
    n = struct.unpack("<I", raw[:4])[0]
    hdr, off = json.loads(raw[4:4 + n]), 4 + n
    for t in hdr["tiles"]:
        las = laspy.read(io.BytesIO(raw[off:off + t["bytes"]]))
        off += t["bytes"]
        for k, v in (("X", las.x), ("Y", las.y), ("Z", las.z), ("c", las.classification), ("i", las.intensity)):
            cols[k].append(np.asarray(v))
X, Y, Z, C, I = (np.concatenate(cols[k]) for k in ("X", "Y", "Z", "c", "i"))
R = 6378137.0
lon = np.degrees(X / R)
lat = np.degrees(2 * np.arctan(np.exp(Y / R)) - np.pi / 2)
keep = (lon >= -118.2915) & (lon <= -118.2795) & (lat >= 34.0175) & (lat <= 34.0258) & ~np.isin(C, [7, 18])
x, y, z, c, inten = (lon[keep] - LON0) * KX, (lat[keep] - LAT0) * 110574, Z[keep], C[keep], I[keep]

# 2. ground DEM (2 m, median of class-2 points, holes interpolated) -> height above ground
res = 2.0
x0, y0 = x.min(), y.min()
nx, ny = int((x.max() - x0) / res) + 1, int((y.max() - y0) / res) + 1
g = c == 2
gk = ((x[g] - x0) / res).astype(int) * ny + ((y[g] - y0) / res).astype(int)
med = pd.DataFrame({"k": gk, "z": z[g]}).groupby("k").z.median()
dem = np.full((nx, ny), np.nan)
dem.flat[med.index.values] = med.values
have, miss = np.argwhere(~np.isnan(dem)), np.argwhere(np.isnan(dem))
dem[tuple(miss.T)] = griddata(have, dem[tuple(have.T)], miss, method="linear")
still = np.argwhere(np.isnan(dem))
if len(still):
    dem[tuple(still.T)] = griddata(have, dem[tuple(have.T)], still, method="nearest")
dem = median_filter(dem, size=3)
h = z - dem[np.clip(((x - x0) / res).astype(int), 0, nx - 1), np.clip(((y - y0) / res).astype(int), 0, ny - 1)]

# 3. building roof heights (95th percentile of points > 2 m inside each OSM footprint) + labels
pts = lambda s: np.array([[float(v) for v in p.split(",")] for p in s.split()])
B = [l.rstrip("\n").split("|") for l in open(OSM) if l.startswith("B|")]
inside = np.zeros(len(x), bool)
heights = {}
for i, b in enumerate(B):
    poly = pts(b[3])
    bb = np.where((x >= poly[:, 0].min()) & (x <= poly[:, 0].max()) & (y >= poly[:, 1].min()) & (y <= poly[:, 1].max()))[0]
    ins = bb[Path(poly).contains_points(np.stack([x[bb], y[bb]], 1))]
    inside[ins] = True
    roof = h[ins][h[ins] > 2.0]
    if len(roof) >= 15:
        heights[i] = {"h": round(float(np.percentile(roof, 95)), 1), "n": int(len(roof))}
json.dump(heights, open("lidar_heights.json", "w"))

lab = np.full(len(x), 3, np.uint8)          # 3 vegetation / other above ground
lab[c == 2] = 0                             # 0 ground
lab[(c != 2) & (h < 0.5)] = 1               # 1 low surface
lab[inside & (h >= 1.5)] = 2                # 2 building
lab[c == 9] = 4                             # 4 water
lab[c == 17] = 5                            # 5 bridge deck
ok = (h > -2) & (h < 120)
x, y, h, lab, inten = x[ok], y[ok], h[ok], lab[ok], inten[ok]

np.savez_compressed("lidar_labeled.npz", xyz=np.stack([x, y, h], 1).astype(np.float32), label=lab, intensity=inten,
                    dem=dem.astype(np.float32), dem_origin=np.array([x0, y0, res]))

# 4. write PLY
col = np.array([[150, 148, 140], [170, 168, 160], [181, 98, 77], [70, 140, 60], [60, 110, 200], [120, 120, 120]], np.uint8)[lab]
v = lab == 3
col[v, 1] = np.clip(110 + h[v] * 4, 110, 220).astype(np.uint8)
dt = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1"), ("l", "u1"), ("i", "<u2")])
arr = np.empty(len(x), dt)
arr["x"], arr["y"], arr["z"], arr["l"], arr["i"] = x, y, h, lab, inten
arr["r"], arr["g"], arr["b"] = col.T
head = ("ply\nformat binary_little_endian 1.0\n"
        "comment USC University Park campus, USGS 3DEP CA_LosAngeles_1_B23 (2023), public domain. Frame: local ENU metres "
        "matching usc_campus.xml (origin lat 34.0216 lon -118.2855); z = height above local ground.\n"
        "comment label: 0 ground, 1 low (<0.5 m), 2 building, 3 vegetation/other above ground, 4 water, 5 bridge\n"
        f"element vertex {len(x)}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\n"
        "property uchar green\nproperty uchar blue\nproperty uchar label\nproperty ushort intensity\nend_header\n")
with open("usc_pointcloud.ply", "wb") as f:
    f.write(head.encode())
    f.write(arr.tobytes())
print(f"{len(x)} points -> usc_pointcloud.ply; roof heights for {len(heights)}/{len(B)} buildings -> lidar_heights.json")
