# Automatic viewer GPU selection

Normal viewer commands now select graphics automatically. No point-cloud density,
meshes, textures, resolution, shadows, HUD content, physics timing or controller
settings are reduced or changed. This is driver/environment selection only.

From `coordination_experiments/`:

```bash
.venv/bin/python run.py campus --map scaled --scene intersection --backend lane_qp --pointcloud --viewer
```

No NVIDIA environment-variable prefix is needed. The terminal prints the selected
renderer before opening the viewer. Campus viewer runs also save `graphics.json`
beside their results. The standalone campus `run.py` supports the same selection.
Unified `synthetic` and `prototype` commands receive graphics selection before
their simulation process starts.

## Teammates and different GPUs

- A working native renderer is preserved, including Intel, AMD, NVIDIA and Apple
  graphics. An NVIDIA GPU is not required.
- On Linux, when the native context fails or reports software rendering, the
  launcher probes available NVIDIA offload and Mesa `DRI_PRIME=1` alternatives.
  It only applies a candidate after a successful non-software renderer probe;
  the NVIDIA candidate must also identify NVIDIA as its vendor.
- Windows and macOS keep native graphics selection. The unified launcher uses
  MuJoCo's `mjpython` helper for macOS viewer processes when it is installed
  alongside Python. Native Windows/macOS and non-NVIDIA hardware have not been
  physically tested in this session; their selection policies are unit-tested.
- On a software-only machine, the viewer retains the original image quality and
  reports the software renderer. Equivalent frame rates cannot be guaranteed on
  different hardware, drivers or remote-desktop setups.

The probe uses an invisible 64×64 GLFW context in a separate process, with an
eight-second timeout per candidate. It needs no `glxinfo` or `nvidia-smi`
installation. Driver errors, missing displays and probe crashes are contained;
automatic mode can leave the OS default available instead of blocking launch.

The launcher does not install drivers, edit shell startup files, reconfigure VNC
or change system-wide settings. It preserves existing explicit graphics-related
environment overrides. The selection runs before importing the viewer's OpenGL
libraries. Original team and supplier entrypoints are unchanged; use this
extension's launchers for automatic selection.

## Diagnose or override

```bash
# Report native renderer, tested alternatives and selected environment changes
.venv/bin/python run.py graphics

# Keep the environment/OS default, without automatic offload changes
.venv/bin/python run.py campus --map scaled --scene intersection --viewer --graphics system

# Explicit Linux NVIDIA offload; fails clearly if NVIDIA does not work
.venv/bin/python run.py campus --map scaled --scene intersection --viewer --graphics nvidia

# Same diagnostic through the standalone campus entrypoint
.venv/bin/python experiments/usc_campus_experiments/run.py --mode graphics
```

`--graphics auto` is the default. `COORD_GRAPHICS=auto|system|nvidia` can set a
personal default; an explicit command flag takes precedence. Existing manual
`__NV_PRIME_RENDER_OFFLOAD`, `__GLX_VENDOR_LIBRARY_NAME`, `DRI_PRIME` and software
or Mesa-driver overrides are respected by auto mode.

Headless experiments, tests, localization tools and `--render` retain their
existing graphics-backend behavior; they do not open a graphics probe solely
because the new selector exists. This change targets interactive GLFW viewers,
not CUDA simulation or GPU-accelerated CBF solving.

## Verified on this workstation

The VNC display `:3` initially selected Mesa llvmpipe (software). NVIDIA offload
selected an RTX 5080. After applying the automatic selection, an actual hidden
MuJoCo context also reported `NVIDIA GeForce RTX 5080/PCIe/SSE2` and
`NVIDIA Corporation`. Full interactive smoothness was not benchmarked by the
automated hidden-context check. The separate three-second interactive smoke run
was interrupted and is not reported as a successful completion test.

23 graphics-policy/isolation checks pass, including native-driver preservation,
non-NVIDIA fallback, explicit overrides, timeout/crash handling, macOS launcher
selection and unchanged non-viewer argument forwarding. See
[graphics_validation.json](provenance/graphics_validation.json).
