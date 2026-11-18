"""Build the MuJoCo world of USC's University Park campus.

    python build_usc.py --out .. --osm usc_osm.txt --signs stop_signs_osm.csv --heights lidar_heights.json \
        --structures lidar_structures.txt --fpm usc_fpm_buildings.geojson [--sign-scale 1.0]

Inputs
  usc_osm.txt               OpenStreetMap extract (buildings B|, roads/paths H|, lawns/plazas G|), (c) OSM contributors, ODbL
  stop_signs_osm.csv        stop signs from OSM highway=stop, placed per approach (facing oncoming traffic)
  lidar_heights.json        roof height per OSM building from the USGS 3DEP 2023 LiDAR (process_lidar.py)
  lidar_structures.txt      solid structures OSM is missing, found in the LiDAR (make_trees.py)
  usc_fpm_buildings.geojson USC building codes + official names (USC FPM GIS points)

Outputs (in --out)
  usc_campus.xml      buildings (visual mesh + exact convex collision pieces + roof name plate + label site),
                      roads/paths/lawns (visual), stop signs
  usc_buildings.csv   id, code, name, centre, height, sources
  stop_signs.csv      id, position, yaw, road
  assets/usc/         meshes, stop-sign texture, building-name atlas
"""
import argparse
import csv
import json
import os
import re
import textwrap

import numpy as np
import shapely
import trimesh
from PIL import Image, ImageDraw, ImageFont
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import polylabel, unary_union

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--osm", required=True)
ap.add_argument("--signs")
ap.add_argument("--sign-scale", type=float, default=1.0)  # 1.0 = real size (30 in sign, ~2.9 m tall)
ap.add_argument("--heights")
ap.add_argument("--structures")
ap.add_argument("--fpm")
A = ap.parse_args()

OUT, SUB = A.out, "usc"
os.makedirs(os.path.join(OUT, "assets", SUB), exist_ok=True)
LAT0, LON0 = 34.0216, -118.2855
KX = np.cos(np.radians(LAT0)) * 111320
CLIP = box((-118.2915 - LON0) * KX, (34.0175 - LAT0) * 110574, (-118.2795 - LON0) * KX, (34.0258 - LAT0) * 110574)
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"

pts = lambda s: [tuple(float(v) for v in p.split(",")) for p in s.split()]
rows = [l.rstrip("\n").split("|") for l in open(A.osm) if l.strip() and not l.startswith("#")]
LIDAR_H = {int(k): v["h"] for k, v in json.load(open(A.heights)).items()} if A.heights else {}
B_rows = [(r, "osm") for r in rows if r[0] == "B"]
if A.structures:
    B_rows += [(l.rstrip("\n").split("|"), "lidar") for l in open(A.structures) if l.startswith("B|")]

fpm = []
if A.fpm:
    for f in json.load(open(A.fpm))["features"]:
        lon, lat = f["geometry"]["coordinates"][:2]
        p = f["properties"]
        fpm.append((Point((lon - LON0) * KX, (lat - LAT0) * 110574), p["code"], p["name"], p.get("aliases", [])))


def clean(poly):
    poly = shapely.make_valid(poly).intersection(CLIP)
    return [shapely.geometry.polygon.orient(g.simplify(0.05), 1.0)
            for g in getattr(poly, "geoms", [poly]) if isinstance(g, Polygon) and g.area > 0.5]


def write_obj(path, V, F):
    with open(path, "w") as f:
        f.write("".join(f"v {x:.3f} {y:.3f} {z:.3f}\n" for x, y, z in V))
        f.write("".join(f"f {a + 1} {b + 1} {c + 1}\n" for a, b, c in F))


def extrude(polys, z0, h):
    m = trimesh.util.concatenate([trimesh.creation.extrude_polygon(p, h) for p in polys])
    m.apply_translation([0, 0, z0])
    return m


def convex_pieces(poly):
    """Triangulate, then greedily merge neighbours while the union stays convex (Hertel-Mehlhorn style)."""
    V, F = trimesh.creation.triangulate_polygon(poly, engine="earcut")
    pieces = [Polygon(V[f]) for f in F]
    merged = True
    while merged:
        merged = False
        for i in range(len(pieces)):
            for j in range(i + 1, len(pieces)):
                a, b = pieces[i], pieces[j]
                if a.distance(b) > 1e-6 or a.intersection(b).length < 1e-6:
                    continue
                u = a.union(b)
                if isinstance(u, Polygon) and abs(u.convex_hull.area - u.area) < 1e-3 * max(u.area, 1):
                    pieces[i] = u.convex_hull
                    pieces.pop(j)
                    merged = True
                    break
            if merged:
                break
    return pieces


def slug(s):
    return re.sub(r"[^A-Za-z0-9]+", "_", s).strip("_").lower()


xml_esc = lambda s: s.replace("&", "&amp;").replace('"', "&quot;").replace("<", "&lt;")

# ------------------------------------------------------------------ name-plate atlas
TW, TH, COLS = 384, 144, 10          # tile size (px) and tiles per atlas row
tiles = []                           # (code, name, kind)


def fit_text(draw, text, max_w, max_h, max_lines, start):
    for size in range(start, 9, -2):
        f = ImageFont.truetype(FONT, size)
        for width in range(60, 6, -2):
            lines = textwrap.wrap(text, width=width)[:max_lines]
            if len(textwrap.wrap(text, width=width)) > max_lines:
                continue
            w = max(draw.textlength(l, font=f) for l in lines)
            hh = len(lines) * size * 1.15
            if w <= max_w and hh <= max_h:
                return f, lines
    f = ImageFont.truetype(FONT, 10)
    return f, textwrap.wrap(text, width=40)[:max_lines]


def render_tile(code, name, kind):
    style = {"usc": ((153, 0, 0), (255, 204, 0), (255, 255, 255)),        # USC cardinal / gold
             "osm": ((60, 64, 80), (255, 255, 255), (235, 235, 235)),
             "none": ((90, 90, 90), (230, 230, 230), (230, 230, 230)),
             "lidar": ((40, 90, 110), (255, 255, 255), (230, 240, 245))}[kind]
    im = Image.new("RGB", (TW, TH), style[0])
    d = ImageDraw.Draw(im)
    d.rectangle([3, 3, TW - 4, TH - 4], outline=(255, 255, 255), width=3)
    if code and name:
        fc = ImageFont.truetype(FONT, 50)
        d.text((TW / 2, 34), code, font=fc, fill=style[1], anchor="mm")
        f, lines = fit_text(d, name, TW - 24, TH - 72, 2, 28)
        y0 = 72 + (TH - 72 - len(lines) * f.size * 1.15) / 2
        for k, l in enumerate(lines):
            d.text((TW / 2, y0 + (k + 0.5) * f.size * 1.15), l, font=f, fill=style[2], anchor="mm")
    else:
        text = code or name
        f, lines = fit_text(d, text, TW - 24, TH - 20, 3, 60)
        y0 = (TH - len(lines) * f.size * 1.15) / 2
        for k, l in enumerate(lines):
            d.text((TW / 2, y0 + (k + 0.5) * f.size * 1.15), l, font=f, fill=style[1], anchor="mm")
    return im


assets, geoms, info, info_signs, plates = [], [], [], [], []
used_site = {}
nb = ncol = 0
fpm_used = set()

# ------------------------------------------------------------------ buildings
osm_i = -1
for r, src in B_rows:
    if src == "osm":
        osm_i += 1
    polys = clean(Polygon(pts(r[3])))
    if not polys:
        continue
    nb += 1
    bid = f"B{nb:03d}"
    osm_name = r[1].split(";")[0]
    h = max(LIDAR_H.get(osm_i, float(r[2])) if src == "osm" else float(r[2]), 3.0)
    main = max(polys, key=lambda p: p.area)

    # USC FPM code + official name: points inside (or within 3 m of) the footprint
    hits = [k for k, (p, *_rest) in enumerate(fpm) if main.buffer(3.0).contains(p)]
    hits.sort(key=lambda k: fpm[k][0].distance(main.centroid))
    code = "/".join(dict.fromkeys(fpm[k][1] for k in hits[:3])) if hits else ""
    usc_name = fpm[hits[0]][2] if hits else ""
    fpm_used.update(hits)
    name = usc_name or osm_name or (r[1] if src == "lidar" else "")
    short = osm_name if (osm_name and len(osm_name) < len(usc_name or "x" * 99)) else (usc_name or osm_name)
    kind = "usc" if code else ("lidar" if src == "lidar" else ("osm" if name else "none"))

    nm = f"{bid.lower()}_{slug(code or name or 'building')}"[:60]
    m = extrude(polys, 0, h)
    write_obj(os.path.join(OUT, "assets", SUB, f"{nm}.obj"), m.vertices, m.faces)
    assets.append(f'<mesh name="{nm}" file="{SUB}/{nm}.obj"/>')
    rgba = {"usc": "0.66 0.36 0.28 1", "osm": "0.66 0.36 0.28 1", "none": "0.78 0.74 0.66 1", "lidar": "0.62 0.66 0.68 1"}[kind]
    geoms.append(f'<geom name="{nm}" class="usc_visual" mesh="{nm}" rgba="{rgba}"/>')
    for p in polys:
        for c in convex_pieces(p):
            xy = np.array(c.exterior.coords)[:-1]
            v = " ".join(f"{x:.2f} {y:.2f} {z:.1f}" for x, y in xy for z in (0, h))
            assets.append(f'<mesh name="{nm}_c{ncol}" vertex="{v}"/>')
            geoms.append(f'<geom class="usc_collision" mesh="{nm}_c{ncol}"/>')
            ncol += 1

    # roof name plate: centred on the pole of inaccessibility, along the long axis
    ctr = polylabel(main, tolerance=0.3)
    r_in = main.exterior.distance(ctr)
    rect = np.array(main.minimum_rotated_rectangle.exterior.coords)[:4]
    e1, e2 = rect[1] - rect[0], rect[2] - rect[1]
    L, S = (np.linalg.norm(e1), np.linalg.norm(e2)) if np.linalg.norm(e1) >= np.linalg.norm(e2) else (np.linalg.norm(e2), np.linalg.norm(e1))
    ax_ = e1 if np.linalg.norm(e1) >= np.linalg.norm(e2) else e2
    th = np.arctan2(ax_[1], ax_[0])
    if th > np.pi / 2: th -= np.pi
    if th <= -np.pi / 2: th += np.pi
    asp = TW / TH
    W = min(0.9 * L, 0.9 * S * asp, 2 * 1.35 * r_in * asp / np.hypot(asp, 1))
    W = float(np.clip(W, 6.0, 60.0))
    Hp = W / asp
    label_text = code if code else ""
    tiles.append((label_text, short if code else (name or bid), kind))
    plates.append((len(tiles) - 1, ctr.x, ctr.y, h + 0.06, th, W, Hp, nm))

    # label site (Rendering > Label > Site in the viewer) - unique name
    disp = f"{code} {short}".strip() if code else (name or bid)
    used_site[disp] = used_site.get(disp, 0) + 1
    if used_site[disp] > 1:
        disp = f"{disp} ({used_site[disp]})"
    geoms.append(f'<site name="{xml_esc(disp)}" class="usc_label" pos="{ctr.x:.1f} {ctr.y:.1f} {h + 2:.1f}"/>')
    info.append((bid, code, name, round(ctr.x, 1), round(ctr.y, 1), round(h, 1), src + ("+usc_fpm" if code else "")))

# atlas image(s) + plate meshes (inline, with texture coordinates)
rows_per = 4096 // TH
per_atlas = COLS * rows_per
n_atlas = (len(tiles) + per_atlas - 1) // per_atlas
for a in range(n_atlas):
    chunk = tiles[a * per_atlas:(a + 1) * per_atlas]
    nrows = (len(chunk) + COLS - 1) // COLS
    atlas = Image.new("RGB", (COLS * TW, nrows * TH), (0, 0, 0))
    for k, t in enumerate(chunk):
        atlas.paste(render_tile(*t), ((k % COLS) * TW, (k // COLS) * TH))
    atlas.save(os.path.join(OUT, "assets", SUB, f"building_names_{a}.png"), optimize=True)
    assets.append(f'<texture name="building_names_{a}" type="2d" file="{SUB}/building_names_{a}.png"/>')
    assets.append(f'<material name="building_names_{a}" texture="building_names_{a}" specular="0" shininess="0" emission="0.25"/>')
for ti, x, y, z, th, W, Hp, nm in plates:
    a, k = divmod(ti, per_atlas)
    nrows = (min(len(tiles) - a * per_atlas, per_atlas) + COLS - 1) // COLS
    col, row = k % COLS, k // COLS
    u0, u1 = col / COLS, (col + 1) / COLS
    v0, v1 = row / nrows, (row + 1) / nrows                 # v measured from the top of the image
    c, s = np.cos(th), np.sin(th)
    corners = [(-W / 2, -Hp / 2), (W / 2, -Hp / 2), (W / 2, Hp / 2), (-W / 2, Hp / 2)]
    V = [(x + c * dx - s * dy, y + s * dx + c * dy, z) for dx, dy in corners]
    UV = [(u0, v1), (u1, v1), (u1, v0), (u0, v0)]           # bottom-left, bottom-right, top-right, top-left
    assets.append(f'<mesh name="{nm}_name" inertia="shell" vertex="{" ".join(f"{p:.2f}" for v in V for p in v)}" '
                  f'texcoord="{" ".join(f"{q:.5f}" for uv in UV for q in uv)}" face="0 1 2 0 2 3"/>')
    geoms.append(f'<geom name="{nm}_name" class="usc_name" mesh="{nm}_name" material="building_names_{a}"/>')

# ------------------------------------------------------------------ flat layers (visual only)
layers = {"grass": (0.002, "0.36 0.55 0.28 1"), "pitch": (0.0025, "0.30 0.52 0.25 1"), "parking": (0.003, "0.42 0.42 0.42 1"),
          "plaza": (0.0035, "0.80 0.74 0.62 1"), "road": (0.004, "0.22 0.22 0.24 1"), "path": (0.005, "0.84 0.80 0.72 1")}
acc = {k: [] for k in layers}
ROADS = {"primary", "secondary", "tertiary", "residential", "unclassified", "trunk", "primary_link", "secondary_link"}
for r in rows:
    if r[0] == "G":
        acc[r[1]].extend(clean(Polygon(pts(r[3]))))
    elif r[0] == "H":
        line = LineString(pts(r[3]))
        poly = line.buffer(float(r[2]) / 2, cap_style="flat" if r[1] in ROADS else "round", join_style="round", quad_segs=3)
        acc["road" if r[1] in ROADS or r[1] == "service" else "path"].extend(clean(poly))
for k, (z, rgba) in layers.items():
    if not acc[k]:
        continue
    u = unary_union(acc[k]).simplify(0.05)
    polys = [g for g in getattr(u, "geoms", [u]) if isinstance(g, Polygon) and g.area > 0.2]
    m = extrude(polys, z - 0.001, 0.001)
    write_obj(os.path.join(OUT, "assets", SUB, f"ground_{k}.obj"), m.vertices, m.faces)
    assets.append(f'<mesh name="ground_{k}" file="{SUB}/ground_{k}.obj"/>')
    geoms.append(f'<geom name="ground_{k}" class="usc_visual" mesh="ground_{k}" rgba="{rgba}"/>')

# ------------------------------------------------------------------ stop signs
nsign = 0
if A.signs:
    N = 512
    img = Image.new("RGB", (N, N), (120, 120, 125))
    dr = ImageDraw.Draw(img)
    oct_pts = lambda rr: [(N / 2 + rr * np.cos(np.radians(22.5 + 45 * k)), N / 2 - rr * np.sin(np.radians(22.5 + 45 * k))) for k in range(8)]
    dr.polygon(oct_pts(N / 2 - 1), fill=(255, 255, 255))
    dr.polygon(oct_pts(N / 2 * 0.92), fill=(196, 18, 30))
    dr.text((N / 2, N / 2), "STOP", fill=(255, 255, 255), font=ImageFont.truetype(FONT, int(N * 0.27)), anchor="mm")
    img.save(os.path.join(OUT, "assets", SUB, "stop_sign.png"))
    R = 0.4124 * A.sign_scale
    T = 0.004 * A.sign_scale
    ang = np.radians(22.5 + 45 * np.arange(8))
    yz = np.stack([R * np.cos(ang), R * np.sin(ang)], 1)
    V = []
    for x in (T / 2, -T / 2):
        V += [(x, 0.0, 0.0)] + [(x, a, b) for a, b in yz]
    VT = [(0.5, 0.5)] + [(0.5 + a / (2 * R), 0.5 + b / (2 * R)) for a, b in yz] + [(0.01, 0.01)]
    grey = len(VT)
    F = []
    for k in range(8):
        k2 = (k + 1) % 8
        F += [((1, 1), (2 + k, 2 + k), (2 + k2, 2 + k2)), ((10, grey), (11 + k2, grey), (11 + k, grey)),
              ((2 + k, grey), (11 + k, grey), (11 + k2, grey)), ((2 + k, grey), (11 + k2, grey), (2 + k2, grey))]
    with open(os.path.join(OUT, "assets", SUB, "stop_sign.obj"), "w") as f:
        f.write("".join(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in V))
        f.write("".join(f"vt {u:.4f} {v:.4f}\n" for u, v in VT))
        f.write("".join("f " + " ".join(f"{a}/{b}" for a, b in tri) + "\n" for tri in F))
    assets += [f'<texture name="stop_sign" type="2d" file="{SUB}/stop_sign.png"/>',
               '<material name="stop_sign" texture="stop_sign" specular="0.3" shininess="0.3"/>',
               f'<mesh name="stop_sign" file="{SUB}/stop_sign.obj"/>']
    HC = 2.51 * A.sign_scale
    PR = 0.03 * max(A.sign_scale, 0.3)
    for row in csv.DictReader(open(A.signs)):
        x, y, yaw = float(row["x_m"]), float(row["y_m"]), float(row["yaw_deg"])
        if not CLIP.contains(Point(x, y)):
            continue
        q = f"{np.cos(np.radians(yaw) / 2):.5f} 0 0 {np.sin(np.radians(yaw) / 2):.5f}"
        geoms.append(f'<body name="stop_sign_{nsign}" pos="{x:.2f} {y:.2f} 0" quat="{q}">'
                     f'<geom class="stop_pole" size="{PR:.3f} {HC / 2:.3f}" pos="-{PR + T:.3f} 0 {HC / 2:.3f}"/>'
                     f'<geom class="usc_visual" type="mesh" mesh="stop_sign" material="stop_sign" pos="0 0 {HC:.3f}"/>'
                     f'<site name="stop_sign_{nsign}" pos="0 0 {HC:.3f}" size="0.05" group="4"/></body>')
        info_signs.append((nsign, round(x, 1), round(y, 1), round(yaw), row["road"]))
        nsign += 1

n_usc = sum(1 for t in info if "usc_fpm" in t[6])
with open(os.path.join(OUT, "usc_campus.xml"), "w") as f:
    f.write(f"""<!--
  USC University Park campus. Local ENU metres: +x east, +y north, origin lat {LAT0} lon {LON0}.
  {nb} buildings: footprints (c) OpenStreetMap contributors (ODbL) + {sum(1 for t in info if t[6].startswith('lidar'))} unmapped structures found in the LiDAR;
  heights measured from USGS 3DEP 2023 LiDAR for {len(LIDAR_H)} buildings; USC building codes/names (USC FPM) on {n_usc}.
  Every building has a roof name plate (geom "<id>_name", group 2) and a label site (Rendering > Label > Site).
  {nsign} stop signs (OSM highway=stop), each facing its oncoming traffic.
  Groups: 0 stop-sign poles (collide) | 2 visual (buildings, roads, paths, lawns, name plates) | 3 building collision pieces.
-->
<mujoco model="usc_campus">
  <compiler meshdir="assets" texturedir="assets"/>
  <default>
    <default class="usc_visual">
      <geom type="mesh" contype="0" conaffinity="0" group="2" density="0"/>
    </default>
    <default class="usc_name">
      <geom type="mesh" contype="0" conaffinity="0" group="2" density="0"/>
    </default>
    <default class="usc_label">
      <site type="sphere" size="0.3" rgba="1 1 1 0.02" group="5"/>
    </default>
    <default class="stop_pole">
      <geom type="cylinder" rgba="0.7 0.7 0.72 1" group="0" density="0"/>
    </default>
    <default class="usc_collision">
      <geom type="mesh" group="3" rgba="0.6 0.3 0.3 0.4" density="0" contype="1" conaffinity="1"/>
    </default>
  </default>
  <asset>
{chr(10).join('    ' + a for a in assets)}
  </asset>
  <worldbody>
{chr(10).join('    ' + g for g in geoms)}
  </worldbody>
</mujoco>
""")

with open(os.path.join(OUT, "usc_buildings.csv"), "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["id", "code", "name", "x_m", "y_m", "height_m", "source"])
    w.writerows(info)
with open(os.path.join(OUT, "stop_signs.csv"), "w") as f:
    f.write("id,x_m,y_m,yaw_deg,road\n")
    f.writelines(f'stop_sign_{i},{x},{y},{yw},"{rd}"\n' for i, x, y, yw, rd in info_signs)
print(f"buildings {nb} (USC code/name on {n_usc}, FPM points matched {len(fpm_used)}/{len(fpm)}), "
      f"collision pieces {ncol}, name plates {len(plates)} in {n_atlas} atlas(es), stop signs {nsign}")
