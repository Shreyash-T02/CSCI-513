# 2026-11-25: Mission Control (port 8092) on the real JetAuto, robot tests

Logs from this day: `twin_dashboard/<time>_session/` (`events.jsonl`, `sensors.csv`,
`tests/<run>/result.json` + `summary.md`, `service_relay_slam.log`) and `robot_logs/`
(`ros1_relay.log`, `relay_lidar.log`). Code fixes: `jetauto_toolkit/` (same commit).

## Test runs

| Session | Run | Outcome | Why |
|---|---|---|---|
| 082750 | hil_cross_2 | no result, page stuck on "Running…" | stopped on step 1, then the result writer crashed on the empty log (fixed) |
| 084941 | 085317 hil_cross_2 | aborted at 6 s: pose lost | SLAM pose frozen at (0, 0) all day (see 1) |
| 084941 | 085410 hil_cross_2 | robot drove forward while the ghost crossed, never stopped at its line | pose frozen: the Agent thought the robot was still 0.55 m before its stop line |
| 084941 | 085702 corridor_2_robot | robot went straight, no left jog | pose frozen: lane keeping saw no error, `s` never advanced |
| 090758 | 3 x intersection_4_robot | aborted after ~1 s: pose lost (0.5 s old) | map->base_footprint limited by slam_toolbox lag (see 2) |
| 092113 | 092450 hil_cross_2 | **behaved correctly**: rolled to 0.61 m (line 0.55 m), waited 8 s for the ghost, GRANTED, drove to 2.86 m | recorded FAIL only because Stop was pressed at 17.5 s, ghost finishes its lane at 17.8 s |
| 092113 | 2 x intersection_4_robot | aborted at 0-1 s: pose lost (0.53-0.75 s old); pose jumped 24 cm in 0.2 s | dashboard process CPU-starved (see 3) |

## What was wrong

1. **Hiwonder's EKF odometry is frozen.** ROS 1 `/odom` (ekf_localization) and its TF
   odom->base_footprint stayed at x = y = 0 (only IMU yaw) while `/odom_raw` (jetauto_odom_publisher)
   counted 32 m of driving. slam_toolbox only updates after odometry moves, so map->base_footprint
   froze too. **Fixed:** `scripts/camera/ros1_relay.yaml` `odom_tf: odom_raw` publishes
   odom->base_footprint from `/odom_raw` and drops the EKF copy (`ekf` restores the old behaviour).
   Not looked at yet: why the EKF ignores odom_raw (config on the host, not changed).
2. **Pose age limited by SLAM.** map->base_footprint is only as fresh as slam_toolbox's map->odom,
   which lags while it matches scans on the Jetson. **Fixed:** pose = latest map->odom x latest
   odom->base (`frames.slam_max_age_s: 5.0` in twin_dashboard.yaml), age = odometry age.
3. **Jetson overloaded (still open).** Load average 17 on 4 cores during the last runs: VS Code +
   Claude Code ~120 % CPU, the dashboard server ~57 % (one Python process: tornado + rclpy + TF),
   slam_toolbox, relay. The relay delivered odom_raw at a steady 50 Hz, but the dashboard saw the
   pose at ~6 Hz and 0.5-0.75 s old, so the 0.5 s pose watchdog aborted the runs.

Also fixed today: result writer crash on a run that stops before its first step; Check space dying
silently (battery history read while being written); twin-simulation tests and the 3D view working
without MuJoCo on the robot (`twin.physics_on_robot: false`); watchdog that aborts when the robot is
commanded to move for 2 s but its pose does not change (`tests.frozen_*`).

## CBF + scheduler

Not the problem. Closed loop on the simulated robot (`./scripts/twin_dashboard.sh --fake`, real
command delay / acceleration / strafing), variant `full` (lock + CBF + margin), all 5 checks pass:

| Scenario | Order through the box | min h | note |
|---|---|---|---|
| hil_cross_2 | 1, 0 | 0.43 | robot waits at its line for the ghost |
| intersection_4_robot | 0, 1, 2, 3 | 0.30 | one car in the box at a time |
| merge_2_robot | 0, 1 | 0.59 | |
| corridor_2_robot | 1, 0 | 0.11 | robot jogs left, waits, drives the shared lane, jogs right; max 7.8 cm off its lane |

## Tomorrow

1. Run the robot with nothing else on the Jetson: close VS Code / Claude Code on the robot
   (use SSH or the laptop), open the page from the laptop. Watch the pose dot (should stay ~40 Hz).
2. If the pose still lags under load: move the dashboard's ROS side (TF lookup, pose) into its own
   process or thread with a MultiThreadedExecutor, or raise `tests.pose_timeout_s` to ~1.0 s.
3. hil_cross_2 again and let it finish (all cars done, ~28 s); then corridor_2_robot,
   intersection_4_robot, merge_2_robot.
4. Stop-line overshoot was 6 cm (0.61 vs 0.55 m): check with the pose fixed.
5. Find out why Hiwonder's ekf_localization does not fuse /odom_raw (host config).
