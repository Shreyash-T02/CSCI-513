# CSCI-513

Project Repo

## Robot descriptions

`Robot_Description files/` holds two ROS 2 description packages:

| Folder | Package | Robot |
|---|---|---|
| `Shaili's_Robot/` | `jetacker_description` | JetAcker (Ackermann steering) |
| `Robot_we_are_going_to_buy/` | `mentorpi_description` | MentorPi (Ackermann + mecanum variants) |

## Viewing the robots

The packages are `.xacro`, which needs ROS to resolve `$(find <pkg>)` and the
`MACHINE_TYPE` / `LIDAR_TYPE` environment variables. `tools/build_urdf.sh`
flattens them into plain URDF and serves a browser-based 3D viewer, so **no ROS
installation is required** — only Python 3.

```bash
./tools/build_urdf.sh --serve
```

That installs `xacro` if missing, generates `viewer/`, starts a local server and
opens the viewer. Without `--serve` it just builds the files.

The viewer has a dropdown with three models, sliders for every movable joint,
and toggles for the grid, origin axes and wireframe.

Re-run the script after editing anything under `Robot_Description files/`.

### Notes

- `viewer/` is generated and gitignored (it contains symlinks to the mesh
  folders, which would not survive a clone). Always regenerate it.
- The viewer must be served over http. Opening `viewer/index.html` directly as
  a `file://` URL will not work — browsers block ES modules and `fetch` there.
- It loads three.js from a CDN, so the first load needs an internet connection.
- Append `?diag=1` to the URL to report load and render state into the server
  log for debugging.
