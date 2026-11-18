"""2D reference maps: usc_map_labeled.png (buildings with USC codes/names, roads, paths, trees, stop signs)
and usc_pointcloud_topdown.png.   python make_map.py <map_dir> usc_osm.txt lidar_structures.txt lidar_labeled.npz"""
import csv, sys
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection, PolyCollection

MAP, OSM, STRUCT, NPZ = sys.argv[1:5]
pts = lambda s: [tuple(float(v) for v in p.split(",")) for p in s.split()]
rows = [l.rstrip("\n").split("|") for l in open(OSM) if l.strip() and not l.startswith("#")]
rows += [l.rstrip("\n").split("|") for l in open(STRUCT) if l.startswith("B|")]
B = list(csv.DictReader(open(f"{MAP}/usc_buildings.csv")))
T = np.array([[float(r["x_m"]), float(r["y_m"]), float(r["crown_radius_m"])] for r in csv.DictReader(open(f"{MAP}/trees.csv"))])
S = list(csv.DictReader(open(f"{MAP}/stop_signs.csv")))

fig, ax = plt.subplots(figsize=(24, 20), dpi=110)
ax.set_facecolor("#ebe7df")
ax.add_collection(PolyCollection([pts(r[3]) for r in rows if r[0] == "G" and r[1] in ("grass", "pitch")], facecolor="#b5d89c", edgecolor="none", zorder=1))
col = {"footway": "#ffffff", "pedestrian": "#fff6dd", "path": "#ffffff", "cycleway": "#d9ecff", "service": "#c9c9c9", "steps": "#e8dcc0"}
H = [r for r in rows if r[0] == "H"]
ax.add_collection(LineCollection([pts(r[3]) for r in H], colors=[col.get(r[1], "#7a7a7a") for r in H],
                                 linewidths=[1.6 if r[1] in col else 3.2 for r in H], zorder=2))
ax.add_collection(PolyCollection([pts(r[3]) for r in rows if r[0] == "B"], facecolor="#b5624d", edgecolor="#6d3426", linewidths=0.4, zorder=3))
from matplotlib.patches import Circle
from matplotlib.collections import PatchCollection
ax.add_collection(PatchCollection([Circle((x, y), r) for x, y, r in T], facecolor=(0.25, 0.55, 0.25, 0.45), edgecolor="none", zorder=4))
for b in B:
    name = b["name"] if len(b["name"]) <= 28 else b["name"][:27] + "…"
    txt = f"{b['code']}\n{name}" if b["code"] else (name or b["id"])
    ax.text(float(b["x_m"]), float(b["y_m"]), txt, fontsize=5.2, ha="center", va="center", zorder=6,
            fontweight="bold" if b["code"] else "normal", bbox=dict(boxstyle="round,pad=0.12", fc=(1, 1, 1, 0.75), ec="none"))
ax.scatter([float(s["x_m"]) for s in S], [float(s["y_m"]) for s in S], marker="8", s=30, c="#c4121e", edgecolors="white", linewidths=0.6, zorder=7, label="stop sign")
ax.scatter([], [], s=60, c=[(0.25, 0.55, 0.25)], label=f"tree ({len(T)})")
ax.legend(loc="lower right", fontsize=12)
ax.set_xlim(-560, 560); ax.set_ylim(-460, 470); ax.set_aspect("equal")
ax.set_xlabel("x (m, east)"); ax.set_ylabel("y (m, north)")
ax.set_title("USC University Park campus: MuJoCo map frame (metres). Buildings/roads © OpenStreetMap contributors; codes USC FPM; trees & heights USGS 3DEP LiDAR", fontsize=13)
fig.tight_layout(); fig.savefig(f"{MAP}/usc_map_labeled.png"); plt.close(fig)

D = np.load(NPZ); xyz = D["xyz"]
sub = xyz[::3]
o = np.argsort(sub[:, 2])
fig, ax = plt.subplots(figsize=(22, 18), dpi=100); ax.set_facecolor("black")
sc = ax.scatter(sub[o, 0], sub[o, 1], c=np.clip(sub[o, 2], 0, 45), s=0.12, cmap="turbo", linewidths=0)
ax.set_aspect("equal"); ax.set_xlim(-560, 560); ax.set_ylim(-460, 470)
fig.colorbar(sc, ax=ax, shrink=0.6).set_label("height above ground (m)")
ax.set_title(f"USC campus LiDAR (USGS 3DEP CA_LosAngeles_1_B23, 2023): {len(xyz):,} points, map frame", fontsize=15)
fig.tight_layout(); fig.savefig(f"{MAP}/usc_pointcloud_topdown.png")
print("maps written")
