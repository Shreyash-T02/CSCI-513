# MuJoCo environment experiments

This subsystem now lives at `coordination_experiments/experiments/mujoco_experiments/`.
Use the parent project's [unified commands](../../README.md) for current setup
and launches. Direct commands below remain available from this subsystem folder;
older repository-root prefixes should include `coordination_experiments/experiments/`.

A working scene setup and importer, separate from `coord_core` and GTSAM.
**The bundled courtyard is synthetic. It is not a USCILab3D reconstruction.**
The real campus geometry has not been obtained; see [DATA_SOURCES.md](DATA_SOURCES.md).

**For the current three-car/four-scene experiment, start with
[THREE_CAR.md](THREE_CAR.md).** Those scenes run our actual CBF, scheduler and
message channel against MuJoCo physics. All three cars are simulated; Car 0 is
reserved for the later hardware connection.
The three-car scenes use the meshes from the local `Shaili's_Robot` description
by default; see [ROBOT_MODEL.md](ROBOT_MODEL.md). The older prototype below still
uses primitive shapes.

## Original geometry-only prototype

From the repository root, on Linux with Python 3.10:

```bash
python3 -m venv mujoco_experiments/.venv
mujoco_experiments/.venv/bin/python -m pip install -r mujoco_experiments/requirements-lock.txt
mujoco_experiments/.venv/bin/python mujoco_experiments/run_scene.py --viewer --scripted-demo --seconds 30
```

The viewer needs a desktop display. Drag to orbit and scroll to zoom. The scene
contains a crossing, brick-colored buildings, planters, and two simplified bases.
The bases have three planar joints, bounded velocity actuators, and physical
obstacle contacts. Their wheel geometry is decorative; this is not a calibrated
mecanum roller/slip model. Dimensions, masses and gains are provisional.

`--scripted-demo` sends timed world-frame velocity commands to demonstrate the
scene. **CBF and scheduler code are not connected.** The 0.30 s demonstration
command delay is explicit, but the plant's servo response has not been fitted to
JetAuto measurements. Omitting the flag leaves the robots stationary.

Headless rendering, tested with EGL on this workspace:

```bash
mujoco_experiments/.venv/bin/python mujoco_experiments/run_scene.py \
  --render --scripted-demo --seconds 12
```

Outputs are in ignored `mujoco_experiments/results/prototype/`:
`preview.png`, `preview.gif`, `trajectory.csv`, and `summary.json`.
The rendered preview is labelled as synthetic. Rendering needs a working EGL
implementation; the physics and tests can run without rendering.

## Import actual geometry

Supported inputs: point clouds in PLY, NPZ (`points` Nx3, optional `colors` Nx3),
ASCII/uncompressed binary PCD, and meshes in OBJ/STL/PLY. Compressed PCD must first
be exported as PLY or uncompressed PCD. PCD colors are not currently imported.

Inputs must be metric and Z-up, with all points registered into a common frame.
A collection of moving lidar scans must be aligned with their sensor poses before
import; stacking unaligned scans would not reconstruct the environment.

From the repository root, after obtaining the actual file:

```bash
mujoco_experiments/.venv/bin/python mujoco_experiments/import_scene.py \
  /path/to/campus_map.ply --crop -8 8 -8 8 --ground-z 0 --voxel .25 \
  --out mujoco_experiments/scenes/generated/campus.xml
mujoco_experiments/.venv/bin/python mujoco_experiments/run_scene.py \
  --scene mujoco_experiments/scenes/generated/campus.xml --viewer
```

Set `--origin X Y Z` to subtract a known local map origin before cropping. Crop
coordinates and `--ground-z` are interpreted after subtracting this origin.
Defaults are examples, not inferred campus calibration.

The importer creates colored surface voxels and collision boxes, plus an assumed
flat ground plane. Meshes are sampled on their surfaces before voxelization.
Points at/below 0.12 m or above 5 m relative to the ground are excluded. A JSON
sidecar records the source hash, coordinate offsets, crop and voxel resolution.
Imports above 12,000 voxels fail explicitly; use a smaller crop or larger voxel.

This is a simplified observed-surface model, not a watertight mesh or validated
free-space map. It does not recreate unobserved surfaces, semantic classes,
textures, curbs, or slopes faithfully. Start with a flat campus section. Imported
scenes contain no robots until suitable spawn locations have been inspected.

## Dataset inspection

`inspect_recording.py` reads complete chunks in a ROS 1 bag or downloaded prefix
without installing ROS. It compares discovered connections with the bag header's
connection count, so it can distinguish missing geometry streams from an
incomplete topic inventory.

For the local samples already downloaded in this workspace:

```bash
mujoco_experiments/.venv/bin/python mujoco_experiments/inspect_recording.py \
  mujoco_experiments/data/usc_2023-03-27.prefix \
  mujoco_experiments/data/usc_2023-06-15.prefix \
  mujoco_experiments/data/usc_2023-12-22.prefix \
  --out mujoco_experiments/results/dataset_audit.json
```

Recordings, generated scenes, images, and the environment are ignored by Git.
The source index and reproduction details are in [DATA_SOURCES.md](DATA_SOURCES.md).

## Verified and next steps

```bash
mujoco_experiments/.venv/bin/python -m unittest discover \
  -s mujoco_experiments -p 'test_*.py' -v
```

The geometry checks cover planar motion, physical collision with imported voxels,
coordinate cropping, ASCII/binary PCD, mesh surface sampling, and invalid imports.
Additional closed-loop tests are documented in THREE_CAR.md. The bundled
scene ran for 12 simulated seconds with finite state and produced the PNG/GIF.
Interactive desktop viewing has not been exercised here.

The four synthetic scenarios now connect the same `coord_core` agents and message
channel. The older `run_scene.py` remains a geometry-only viewer with scripted
motion. Next: resolve the closed-loop failures, obtain a registered campus map,
verify scale/ground/collision geometry, and build the ROS/HIL adapter. Existing
FastSim results and the new MuJoCo results should be reported separately.
