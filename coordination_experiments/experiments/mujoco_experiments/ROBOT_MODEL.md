# Robot visuals from the local CSCI-513 workspace

The three-car MuJoCo scenes now use the model in:

```
Robot_Description files/Shaili's_Robot/
```

The package name is `jetacker_description`; the robot name is `jetacker`.
The selected appearance comes from `urdf/jetacker.urdf.xacro`, the chassis included
by `urdf/jetacker.xacro`. The nine referenced STL files are loaded directly from
its `meshes/` directory. No copy from AME505 or an external robot repository is
used by this implementation.

`urdf_visuals.py` reads the selected file's literal URDF link/visual/joint
structure, composes ancestor origins at zero joint angles, and resolves its
`package://jetacker_description/` mesh references into this workspace. Materials
come from `urdf/materials.xacro`. The back shell is recolored per car for
identification; other source colors are retained. The visual frame is aligned
to `base_footprint` on the ground rather than placed at the planar body's centre.

No full Xacro engine is required: the selected chassis has numeric origins for
all visual links and ancestors. Inertia macros are not evaluated. Nonliteral
origins on a future visual ancestor will fail explicitly instead of being
silently guessed. The empty lidar-frame link's Xacro expression is not needed
for the mesh graph and is not used as sensor calibration.

## Appearance versus physical model

This imports the robot's chassis, back shell, camera/pan mount, lidar and wheels
as visuals. The model still has the existing three planar X/Y/yaw coordinates
per car, the configured collision disc, and the same mass, inertia and velocity
actuators as before. The source mesh visuals have collisions disabled and add no
mass. Tests check mesh presence on all three cars and identical simulated
trajectories with the original primitive appearance.

The model should therefore be described as **Shaili's JetAcker URDF visuals on
the planar test plant**. It is not a calibrated JetAuto mecanum dynamics model,
and it does not simulate tire slip or wheel-driven steering.

The same directory also includes `jetacker_steering.xacro` and
`jetacker_steering.urdf.xacro`, which add rolling rear-wheel joints and front
steering knuckles. These are Ackermann-style joints. Importing and validating
that wheel-driven plant is a separate change; this update does not silently
switch the CBF/control model or change past controller results.

## View it

From the repository root:

```bash
cd mujoco_experiments
.venv/bin/python run_scenarios.py --scene intersection --viewer
```

Shaili's mesh appearance is the default. Use `--robot-model primitive` to compare
with the previous proxy. `run_scene.py` remains the older two-car geometry-only
prototype and does not use this mesh importer.

The generated `scene.xml` references the local source mesh paths. Regenerate it
with `run_scenarios.py` after moving the workspace to a different filesystem
location. The model files themselves stay in their original repository folder.
