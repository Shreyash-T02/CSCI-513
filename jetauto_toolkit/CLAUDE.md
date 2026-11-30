# jetauto_toolkit: notes for working on this repo

Toolkit for Nirmal's Hiwonder JetAuto (mecanum, Jetson, Ubuntu 22.04 / ROS 2 Humble container on
a ROS 1 Melodic host) and the CSCI-513 coordination project (team repo: Shreyash-T02/CSCI-513).

On a desktop: clone branch `nirmal/coord-dashboard` of Shreyash-T02/CSCI-513 and run
`./jetauto_toolkit/scripts/coord_dashboard.sh`; it then tests that same checkout (no extra clone)
and writes results to `jetauto_recordings/coord_dashboard/`.

## Standing preferences (always follow)

- Show the exact shell/ROS commands that run on the robot, in a code block; wrapper scripts echo
  each command (`+ cmd`) before running it.
- Tunable values go in a commented YAML next to the script, never hard-coded in the .py.
- The CSCI-513 repo is the team's homework: never edit its code, docs, config or .gitignore.
  Recordings/results go only in `CSCI-513/jetauto_recordings/`. Commit or push there only when asked.
- Never add AI/Claude attribution (Co-Authored-By lines, "generated with ..." notes) to commits,
  PRs, READMEs or generated files.

## Layout

| Path | What |
|---|---|
| `scripts/` | robot scripts: `env.sh` (sourced by all), `relay_slam.sh`, `dashboard.sh` (sensor dashboard, port 8090), teleop, speed tests |
| `scripts/coord_dashboard.sh` + `scripts/coord_dashboard/` | CSCI-513 coordination dashboard (port 8091); see its README.md |
| `scripts/twin_dashboard.sh` + `scripts/twin_dashboard/` | Mission Control (port 8092): status bar, MuJoCo campus twin, keyboard driving, starts relay_slam itself; see its README.md |
| `scripts/render_videos.sh` + `twin_dashboard/render_video.py/.yaml` | one .mp4 per scenario on the campus twin (overview -> zoom -> run -> result) for Final Cut; Mac/laptop only |
| `twin_assets/` (not in this repo) | campus twin copied from `origin/shreyash-dev` by `fetch_twin_assets.sh` |
| `host/` | scripts for the robot's host OS (Wi-Fi, chrony, RustDesk, SSD) |
| `CSCI-513/` (not in this repo) | clone of the team repo, branch `jetauto-recordings` |
| `CSCI-513-hil/` (not in this repo) | git worktree of `origin/fix/granted-commit-point` (newest HIL code), created by coord_dashboard.sh |
| `coord_ws/` (not in this repo) | colcon build of coord_msgs + coord_ros |

## State of the coordination work (Nov 24, 2026)

- Newest team code: `stage2` (two-machine ghost setup, Nov 12) + `fix/granted-commit-point`
  (lock fix, Nov 18); `shreyash-dev` (Nov 24) adds campus maps / MentorPi fleet but not the
  two-machine ghost launch.
- Dashboard results: see `scripts/coord_dashboard/README.md` "Results". Everything passes except
  the 8-car intersection_N on the Jetson alone (needs ghosts on a desktop/laptop).
- Next steps: real-robot run of hil_cross_2, then the `_robot` scenarios (Real robot tab;
  start `./relay_slam.sh` first); two-machine runs with the desktop running
  `ros2 launch coord_ros hil_ghosts.launch.py` (same ROS_DOMAIN_ID, chrony on both).
- Desktop: `./scripts/coord_dashboard.sh` runs all offline tests there too (and the ROS ones if
  ROS 2 Humble is installed), so heavy runs don't have to use the Jetson's 4 GB.
