"""Point-cloud deliverables from lidar_labeled.npz (process_lidar.py).

    python make_pointcloud_files.py lidar_labeled.npz <map_dir> <pointcloud_dir>

<pointcloud_dir>/usc_pointcloud.laz      all points (~9.9 M), LAS 1.2 point format 3 (RGB), ASPRS classes
<pointcloud_dir>/usc_pointcloud_1m.ply   subsample, first point per 1 m voxel for quick viewing
<map_dir>/usc_pointcloud_overlay.xml     MuJoCo visual overlay: top surface per 1.2 m cell, coloured by height
<map_dir>/assets/pointcloud/*.msh
"""
import os
import struct
import sys

import laspy
import numpy as np
import pandas as pd

NPZ, MAP, PC = sys.argv[1:4]
os.makedirs(PC, exist_ok=True)
D = np.load(NPZ)
xyz, lab, inten = D["xyz"], D["label"], D["intensity"]

# colours: ground grey, low light grey, building brick, vegetation green shaded by height, bridge grey
col = np.array([[150, 148, 140], [170, 168, 160], [181, 98, 77], [70, 140, 60], [60, 110, 200], [120, 120, 120]], np.uint8)[lab]
v = lab == 3
col[v, 1] = np.clip(110 + xyz[v, 2] * 4, 110, 220).astype(np.uint8)
# label -> ASPRS class: ground 2, low 1, building 6, vegetation/other: <0.5 m 3, <2 m 4, else 5, water 9, bridge 17
asprs = np.array([2, 1, 6, 5, 9, 17], np.uint8)[lab]
asprs[(lab == 3) & (xyz[:, 2] < 2.0)] = 4
asprs[(lab == 3) & (xyz[:, 2] < 0.5)] = 3

# ---- LAZ (all points)
hdr = laspy.LasHeader(point_format=3, version="1.2")
hdr.scales = np.array([0.01, 0.01, 0.01])
hdr.offsets = np.array([0.0, 0.0, 0.0])
las = laspy.LasData(hdr)
las.x, las.y, las.z = xyz[:, 0].astype(np.float64), xyz[:, 1].astype(np.float64), xyz[:, 2].astype(np.float64)
las.classification = asprs
las.intensity = inten
las.red, las.green, las.blue = (col[:, 0].astype(np.uint16) * 257, col[:, 1].astype(np.uint16) * 257, col[:, 2].astype(np.uint16) * 257)
las.write(os.path.join(PC, "usc_pointcloud.laz"))

# ---- PLY subsample (first point per 0.75 m voxel)
k = np.floor(xyz / 1.0).astype(np.int64)
key = (k[:, 0] + 2000) * 10 ** 8 + (k[:, 1] + 2000) * 10 ** 4 + (k[:, 2] + 100)
_, first = np.unique(key, return_index=True)
dt = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1"), ("l", "u1"), ("i", "<u2")])
arr = np.empty(len(first), dt)
arr["x"], arr["y"], arr["z"] = xyz[first].T
arr["r"], arr["g"], arr["b"] = col[first].T
arr["l"], arr["i"] = lab[first], inten[first]
head = ("ply\nformat binary_little_endian 1.0\n"
        "comment USC campus, USGS 3DEP CA_LosAngeles_1_B23 (2023), 1 m voxel subsample. Frame = MuJoCo map "
        "(local ENU m, origin lat 34.0216 lon -118.2855), z = height above ground.\n"
        "comment label: 0 ground, 1 low (<0.5 m), 2 building, 3 vegetation/other above ground, 4 water, 5 bridge\n"
        f"element vertex {len(arr)}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\n"
        "property uchar green\nproperty uchar blue\nproperty uchar label\nproperty ushort intensity\nend_header\n")
with open(os.path.join(PC, "usc_pointcloud_1m.ply"), "wb") as f:
    f.write(head.encode())
    f.write(arr.tobytes())

# ---- MuJoCo overlay: highest point in each 1.2 m cell (roofs, canopy), coloured by height band
CELL, R = 1.5, 0.5
sel = np.isin(lab, [2, 3, 5]) & (xyz[:, 2] > 0.5)
p = xyz[sel]
k2 = np.floor(p[:, :2] / CELL).astype(np.int64)
df = pd.DataFrame({"k": (k2[:, 0] + 2000) * 10 ** 5 + (k2[:, 1] + 2000), "z": p[:, 2], "i": np.arange(len(p))})
p = p[df.loc[df.groupby("k").z.idxmax(), "i"].values]
bands = [0, 3, 6, 10, 15, 20, 30, 45, 200]
turbo = ["0.19 0.07 0.23", "0.27 0.39 0.86", "0.13 0.67 0.86", "0.18 0.87 0.54", "0.64 0.99 0.24",
         "0.98 0.73 0.21", "0.94 0.35 0.13", "0.60 0.04 0.01"]
tet = np.array([[1, 1, 1], [1, -1, -1], [-1, 1, -1], [-1, -1, 1]], np.float32) * R / np.sqrt(3)
tf = np.array([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]], np.int32)
os.makedirs(os.path.join(MAP, "assets", "pointcloud"), exist_ok=True)
for f in os.listdir(os.path.join(MAP, "assets", "pointcloud")):
    os.remove(os.path.join(MAP, "assets", "pointcloud", f))
assets, geoms = [], []
for b in range(len(bands) - 1):
    q = p[(p[:, 2] >= bands[b]) & (p[:, 2] < bands[b + 1])]
    if len(q) == 0:
        continue
    V = (q[:, None, :] + tet[None]).reshape(-1, 3).astype(np.float32)
    F = (tf[None] + 4 * np.arange(len(q))[:, None, None]).reshape(-1, 3).astype(np.int32)
    with open(os.path.join(MAP, "assets", "pointcloud", f"h{bands[b]:02d}.msh"), "wb") as f:
        f.write(struct.pack("<4i", len(V), 0, 0, len(F)))
        f.write(V.tobytes())
        f.write(F.tobytes())
    assets.append(f'    <mesh name="pc_h{bands[b]:02d}" file="pointcloud/h{bands[b]:02d}.msh" inertia="shell"/>')
    geoms.append(f'    <geom name="pc_h{bands[b]:02d}" type="mesh" mesh="pc_h{bands[b]:02d}" rgba="{turbo[b]} 1" '
                 f'contype="0" conaffinity="0" group="1" density="0"/>')
with open(os.path.join(MAP, "usc_pointcloud_overlay.xml"), "w") as f:
    f.write(f"""<!--
  USGS 3DEP 2023 LiDAR (CA_LosAngeles_1_B23, public domain) as a visual-only overlay: the highest return in every
  {CELL} m cell over buildings, trees and the bridge ({len(p)} points), coloured by height above ground
  (purple < 3 m ... dark red > 45 m). Same frame as the map. Geom group 1: toggle with key "1" in the viewer.
  Full cloud: usc_pointcloud.laz (all {len(xyz)} points) and usc_pointcloud_1m.ply.
-->
<mujoco model="usc_pointcloud">
  <compiler meshdir="assets"/>
  <asset>
{chr(10).join(assets)}
  </asset>
  <worldbody>
{chr(10).join(geoms)}
  </worldbody>
</mujoco>
""")
print(f"laz {len(xyz)} pts, ply {len(arr)} pts, overlay {len(p)} pts")
