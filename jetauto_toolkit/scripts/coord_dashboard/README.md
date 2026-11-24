# Coordination dashboard (CSCI-513 CBF + lease-lock scheduler + ghost cars)

One command, on the robot or on a desktop:

```bash
~/share/tmp/jetauto_toolkit/scripts/coord_dashboard.sh      # robot (Jetson container)
./scripts/coord_dashboard.sh                                # desktop, from the toolkit folder
```

Open the printed address (port 8091) and press **Run all tests**. Ctrl+C stops the dashboard
and every test it started. Settings live in `coord_dashboard.yaml`; nothing to edit in the Python.

On first start the script clones `Shreyash-T02/CSCI-513` if needed, checks out the newest HIL
branch (`origin/fix/granted-commit-point` = `stage2` + the Nov 18 lock fix) as a separate
worktree `CSCI-513-hil/`, and builds `coord_msgs` + `coord_ros` into `coord_ws/` (about 2 min on
the Jetson). The team repo itself is never edited.

## Tabs

| Tab | What it does |
|---|---|
| Tests | every test with ▶ Run / ■ Stop, Run all, live map while a ROS test runs (cars, lock state, CBF status, fail-safe), and after a run: replay with play/slider, metrics table of the 4 variants, speed-vs-time and lock-state timeline charts, the exact command and the log |
| Real robot | pick a scenario, robot-only or robot + laptop, variant and speed cap; shows where to put the robot, the floor it needs, and the exact robot (and laptop) commands; refuses to look ready without SLAM pose and motor driver |
| Scenarios & fit | which scenario fits this robot and floor, and a map of each |

E-STOP (red button or space bar) publishes `/car0/estop=true` (hw_adapter latches zero velocity),
zero Twist on `/controller/cmd_vel`, and stops every test.

## Tests ("Run all")

| Group | Command (shown on the page) | PASS means |
|---|---|---|
| Compatibility | internal checks | ROS, build, motor driver, SLAM TF, chrony, load |
| Unit tests | `python3 -m pytest -q -m 'not slow'` in the repo | all pass (`test_sweep.py` skipped without pyarrow) |
| CBF + scheduler, simulation size | `sim_job.py` = repo fastsim, measured Nov 8 Wi-Fi trace, all 4 variants | `full`: no collision, no barrier/mutex violation, no deadlock |
| CBF + scheduler, robot size | same on `scenarios/*_robot.yaml`, v_max 0.25 | same |
| ROS 2 + ghosts, fake robot | `launch/hil_dry_run_light.launch.py fake:=true sim_time:=true` on `ROS_DOMAIN_ID=77` | SIM_DONE: all finished, no collision, max 1 car in the box |

Fake-robot runs use their own ROS domain (77), so they can never drive the real robot.
Real-robot runs are never part of Run all.

## Results on the Jetson (Nov 24, 2026)

- Unit tests: 387 passed; 1 failed only because pyarrow/fastparquet is not installed (sweeps).
- CBF + scheduler (fastsim, measured Wi-Fi): all 9 scenarios PASS with `full`. The ablations
  fail as designed: `cbf_only` deadlocks (intersection_4/N, corridor_2, hil_cross_2),
  `fifo_only` collides 3 times in intersection_N.
- ROS 2 + ghost cars, fake robot: hil_cross_2, intersection_4_robot, merge_2_robot,
  corridor_2_robot PASS. intersection_N_robot (8 cars) overloads the Jetson alone: run its
  ghosts on a laptop/desktop (two-machine).

## Why robot-sized scenarios (`scenarios/`)

The repo's intersection_4 / intersection_N / merge_2 / corridor_2 make car 0 drive 14-16 m at
0.5 m/s. The `_robot` copies keep the same situation in about 5.5-6.4 m at 0.25 m/s (the
hw_adapter speed cap). Two geometry changes were needed for the intersections, found in ROS
runs (fastsim's near-zero latency hides them):

- lanes 1.0 m apart instead of 0.8 m, and the box ±1.3 m instead of ±1.0 m. Otherwise a car
  waiting at its stop line sits 0.8 m from the lane of the car that holds the lock. The CBF needs
  0.7 m (2 × radius + d_min) plus the latency margin r(τ), so the crossing car crawls past at
  ~0 m/s. This is the same effect the repo's hil_cross_2 comment describes.

## Why `launch/hil_dry_run_light.launch.py`

Same nodes as the repo's `hil_dry_run.launch.py`, plus `sim_rate_hz` (default 50, repo 200) and
`relay_tick_s` (default 0.01, repo 0.002). `sim_env` assumes every step lasts 1/rate; on a loaded
Jetson (load ~12 with VS Code open) a 200 Hz timer falls behind and the ghosts move in slow
motion (car 2 reported 0.25 m/s but moved ~0.03 m/s), so a 4-car run never finished.
Worth telling the team: sim_env could integrate with the measured dt instead of 1/rate.

## Files

```
scripts/coord_dashboard.sh              the one command
scripts/coord_dashboard/
  coord_dashboard.yaml                  all settings (port, paths, domains, v_cap, floor size, tests)
  server.py                             tornado web server + rclpy monitors + test runner
  index.html                            the page (no external assets, works offline)
  sim_job.py                            offline CBF/scheduler test: one scenario, 4 variants -> result.json
  scenarios/*_robot.yaml                robot-sized scenarios
  launch/hil_dry_run_light.launch.py    lighter dry-run launch for the Jetson
```

Each run writes `log.txt` and `result.json` to `CSCI-513/jetauto_recordings/coord_dashboard/<time>_<test>/`.
