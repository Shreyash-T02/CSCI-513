# USC University Park campus: MuJoCo map + Hiwonder JetAuto + LiDAR

USC's main campus with:
- every building labeled,
- real stop signs,
- roads, paths and lawns,
- 4,521 trees from LiDAR,
- a Hiwonder JetAuto you can drive with the keyboard.

The point cloud is in the separate `usc_pointcloud.zip`.

## Scale: 1:10 by default
At real scale the 30 cm JetAuto is invisible on a 1 km campus, so the driving scenes use a **1:10 map**:
- The campus is 111 × 92 m, buildings are 0.3–5 m tall, trees 0.4–4 m.
- A 3.6 m lane becomes 36 cm, so the 26 cm-wide JetAuto fills about 70% of it, like a real car.
- A stop sign's face is 25 cm high, about the car's camera height.

The car itself is **not** scaled. Its lidar still reaches 12 m, which now covers 120 m of campus.

| Scale | Files | Notes |
|---|---|---|
| 1:10 | `usc_map_1to10.xml`, `usc_drive_1to10.xml`, `usc_drive_pointcloud_1to10.xml` | default for `drive_usc.py` |
| real (1:1) | `usc_map.xml`, `usc_drive.xml`, `usc_drive_pointcloud.xml` | true metres |
| anything else | `python scale_map.py 14` → `usc_*_1to14.xml` | at 1:14 a lane (26 cm) equals the car's width |

- Scaled files store the scale as `<numeric name="map_scale">`.
- Map coordinates = real metres × scale.
- The CSV files stay in real metres; `drive_usc.py` converts them for you.
- In the scaled files angles are in **radians**: `scale_map.py` writes the map with `compiler angle="radian"`.

## Quick start
```
pip install -U "mujoco>=3.3"
mjpython drive_usc.py        # macOS (MuJoCo's viewer needs mjpython on Mac)
python drive_usc.py          # Linux / Windows
mjpython drive_usc.py --scene usc_drive_pointcloud_1to10.xml   # same, with the LiDAR overlay
mjpython drive_usc.py --scene usc_drive.xml                    # real-scale map
```
Click the MuJoCo window, then drive:

| Key | Action |
|---|---|
| ↑ / ↓ | forward speed +/- 0.1 m/s (speeds latch, like `teleop_twist_keyboard`) |
| ← / → | turn left / right, +/- 0.3 rad/s |
| `-` / `=` | strafe left / right, +/- 0.1 m/s (mecanum) |
| Space | stop |
| `9` | respawn at the start |
| `8` | camera: chase → top-down on the car → whole campus (scroll zooms in every view) |
| `7` | floating building-name labels on/off |
| `1` | point-cloud overlay on/off (in the `_pointcloud` scene) |

Letters and 0–5 are MuJoCo's own viewer shortcuts (wireframe, contacts, groups…), so they aren't used for driving.

You can also type commands in the terminal, then press Enter:
- `v 0.5 0 0.3` sets the body velocity (vx m/s, vy m/s, wz rad/s).
- `stop` stops the car.
- `goto RTH` teleports next to a building. It accepts a USC code, an id like `B042`, or part of a name.
- `goto -20 -13 90` teleports to x, y in map metres (and an optional yaw in degrees).
- `where` prints the pose, the nearest building and the closest lidar return.
- `help` lists the commands.

The on-screen panel shows the commanded speed, the pose, the closest lidar return, and **COLLISION** when the car touches anything.

## Files
| File | What it is |
|---|---|
| `usc_drive.xml` | Map + one JetAuto (`car0_`) at the Watt Way / Downey Way 4-way stop. |
| `usc_drive_pointcloud.xml` | The same, plus the LiDAR overlay. |
| `usc_map.xml` | The map only, no cars. Use it as the base for your own scenes. |
| `usc_campus.xml` | Buildings, name plates, roads/paths/lawns and stop signs, for `<include>`. |
| `usc_trees.xml` | Trees, for `<include>`. Remove that line from `usc_map.xml` if you don't want them. |
| `usc_pointcloud_overlay.xml` | The LiDAR as a visual overlay: about 300k points coloured by height, geom group 1. |
| `jetauto.xml`, `jetauto_sim.py` | The robot model, plus a helper with `cmd_vel()`, `scan()` (2D lidar), `camera()` and `imu()`. |
| `drive_usc.py` | Keyboard and terminal driving. |
| `usc_buildings.csv` | Every building's id, USC code, name, centre, height and data source. |
| `trees.csv`, `stop_signs.csv` | Every tree (position, height, crown) and stop sign (position, facing, road). |
| `usc_map_labeled.png`, `usc_pointcloud_topdown.png` | 2D reference maps. |
| `source/` | Raw data and the scripts that rebuild everything (see below). |

## What's in the map
- **Frame:** local ENU metres.
  - +x is east, +y is north, z is up, and the ground is z = 0.
  - The origin is at lat 34.0216, lon −118.2855.
  - To convert: `x = (lon + 118.2855) * 92265.0`, `y = (lat - 34.0216) * 110574`.
  - The map covers about 1.1 × 0.93 km, between Jefferson, Exposition, Vermont and Figueroa.
- **Buildings (266):**
  - Footprints come from OpenStreetMap.
  - 7 extra solid structures that OSM is missing were found in the LiDAR.
  - Heights were measured from the 2023 USGS LiDAR for 255 of them.
  - Collision uses exact convex pieces (group 3), so cars and lidars hit the real wall shapes.
- **Labels on every building:**
  - Each roof carries a name plate baked into the MuJoCo file. It's the USC cardinal/gold plate with the official code and name for the 124 buildings in USC's facilities list.
  - Other named buildings get a grey plate, and unnamed ones show their id (`B###`, see `usc_buildings.csv`).
  - Each building also has a label site: *Rendering → Label → Site*.
  - `drive_usc.py` floats names over the buildings near the car (key `7`).
- **Stop signs (47):**
  - They're placed at the stops OpenStreetMap tags as `highway=stop`, on the right of the road and facing oncoming traffic.
  - They're real size, and their poles collide.
- **Trees (4,521):**
  - Each tree was found in the LiDAR (crown segmentation), with its measured height and crown size.
  - The trunk collides and shows up on lidar (group 0). The canopy is visual only (group 2).
  - Trunks that landed on a road were nudged onto the sidewalk.
- **Roads, walkways, lawns, plazas, parking:** these are flat visual layers (group 2). The car drives on the ground plane.
- **Physics:** the arena is set to `<size memory="256M"/>` because the map has about 11k geoms.

## Adding your own cars (real + ghost)
The example below is for the real-scale `usc_map.xml`, where angles are in degrees. For the 1:10 map, multiply positions by 0.1 and give yaw in radians, e.g. `pos="-21.67 -12.91 0" euler="0 0 -0.4887"`, as in `usc_drive_1to10.xml`.
```xml
<asset><model name="jetauto" file="jetauto.xml"/></asset>
<worldbody>
  <frame pos="-216.67 -129.06 0" euler="0 0 -28"><attach model="jetauto" body="jetauto" prefix="car0_"/></frame>
  <frame pos="-195.0 -140.0 0"   euler="0 0 152"><attach model="jetauto" body="jetauto" prefix="ghost1_"/></frame>
</worldbody>
```
- Yaw is in degrees.
- In Python, call `JetAuto(model, data, prefix="ghost1_")` for each car.
- For ghost cars that must not physically collide, set `contype="0" conaffinity="0"` on their geoms, or drive them as mocap bodies.
- `drive_usc.py --prefix ghost1_` drives a different car.

## Point cloud (`usc_pointcloud.zip`)
- **`usc_pointcloud.laz`:** all 9.9 M points, about 0.8 m spacing. It's LAS 1.2 point format 3 with RGB, and opens in CloudCompare, QGIS, PDAL or Python `laspy`.
  - Coordinates are in the map frame. `z` is height above local ground; the ground was flattened with a 2 m DEM, so the cloud sits on the MuJoCo floor.
  - Classes: 2 ground, 1 low surface, 6 building (inside a footprint), 3/4/5 vegetation and other things by height (trees, poles, parked cars), 17 bridge deck.
  - Noise classes were removed.
- **`usc_pointcloud_1m.ply`:** a 2.6 M-point subsample (1 m voxels) with RGB, `label` and `intensity`, for Open3D and MeshLab.
- **Source:** USGS 3DEP `CA_LosAngeles_1_B23` (2023), which is public domain. It came from the public AWS Entwine tiles at octree depths 0–11.

## Rebuild (from `source/`)
```
python process_lidar.py usc_lidar_tiles.bin usc_lidar_tiles_d11.bin usc_osm.txt   # -> lidar_labeled.npz, lidar_heights.json
python make_trees.py lidar_labeled.npz usc_osm.txt ..                            # -> usc_trees.xml, trees.csv, lidar_structures.txt
python build_usc.py --out .. --osm usc_osm.txt --signs stop_signs_osm.csv --heights lidar_heights.json \
    --structures lidar_structures.txt --fpm usc_fpm_buildings.geojson [--sign-scale 0.15]
python make_pointcloud_files.py lidar_labeled.npz .. ../../usc_pointcloud
python make_map.py .. usc_osm.txt lidar_structures.txt lidar_labeled.npz
```
- The two `usc_lidar_tiles*.bin` files (22 MB and 53 MB of raw LiDAR) are in your Downloads.
- `--sign-scale 0.15` makes robot-sized stop signs.

## Known limits
- **Building outlines:** footprints are OSM outlines, so balconies, arcades and overhangs are solid blocks.
- **Tree positions:** trees are placed at their crown centres, so a leaning trunk can be off by about 1 m.
- **Missing obstacles:** small structures under tree canopy, low shade canopies (under 6 m) and anything built after 2023 aren't in the collision map. They may still show in the point cloud.
- **Road surface:** the map is flat. The real campus slopes a few metres, and that slope was removed.

## Credits
- Buildings, roads, paths and stop-sign locations: © OpenStreetMap contributors, ODbL. Keep this attribution if you publish the map.
- Building codes and official names: USC Facilities Planning & Management (FPM) GIS.
- LiDAR, building heights and trees: U.S. Geological Survey 3D Elevation Program, public domain.
- JetAuto model: converted from Hiwonder's `jetauto_description` URDF.
