# Hardware measurements (HIL robot)

What we know about the real robot, where each number comes from, and what is still
missing. Reproduce any of it with:

```bash
python -m hwid.report <bag folder or .db3> [--json out.json] [--lidar-yaw 180]
```

Use `--lidar-yaw 180` for bags without `/tf_static` (the JetAuto's lidar faces backwards).

`hwid` reads rosbag2 sqlite files directly, so no ROS install is needed.

## Sources

| Date | Source | From | Contents |
|---|---|---|---|
| Nov 1, 2026 | WhatsApp video, 27 s | Nirmal | robot driving by teleop: mecanum wheels, depth camera, Jetson |
| Nov 3, 2026 | `slow_drive_20261103_0455` bag, 36.4 s, 10 146 messages | Nirmal | scripted slow test: turn ±0.3 rad/s for 5 s each, then 0.08 m/s forward and back for 4 s each |
| Nov 8, 2026 | `speed_test_20261108_0920` and `_0925` (two runs, 0925 recommended), branch `jetauto-recordings` | Nirmal | straight runs at 0.2, 0.3, 0.5 m/s, each ended by a hard stop; 1200-ping Wi-Fi test per run; e-stop wiring |

The Nov 3 bag is not committed (9.3 MiB); ask Nirmal or Shaili for a copy. The Nov 8 runs,
with Nirmal's own analysis and scripts, are in `jetauto_recordings/` on the
`jetauto-recordings` branch.

## How the robot's software is set up (Nov 8)

Hiwonder's **ROS 1** stack still runs on the robot and owns the lidar and the motor board
(it restarts itself if stopped). Nirmal's `ros1_relay.py` bridges it to ROS 2:

| ROS 1 (Hiwonder) | ROS 2 (ours) | Direction |
|---|---|---|
| `/scan` (front half only) | `/scan`, `/scan_raw` | robot → us |
| `/imu` | `/imu` | robot → us |
| `/ros_robot_controller/battery` | same | robot → us |
| `/jetauto_controller/cmd_vel` | **`/controller/cmd_vel`** | us → robot; capped at 0.6 m/s and 1.5 rad/s; the relay sends a stop after 0.5 s without a command |

- **E-stop:** Xbox **B** latches a stop and **Start** releases it. The dashboard E-STOP
  button does the same. Both publish `/estop` (`std_msgs/Bool`, latched), and the dashboard
  also publishes **`/car0/estop`**, which `hw_adapter` listens to.
- **Gap for HIL:** the relay does **not** forward TF or the SLAM pose. `hw_adapter` needs
  `map → base_footprint`, as the Nov 3 bag had it. In the relay setup, either the relay
  must also forward the pose or TF, or SLAM has to run in ROS 2 on the relayed `/scan`.

## What the robot runs (corrects TEAM_HANDOFF.md)

| Item | TEAM_HANDOFF.md said | The Nov 3 bag shows |
|---|---|---|
| Middleware | ROS 1 Melodic | **ROS 2** (rosbag2 sqlite, format version 5) |
| Velocity command | `/jetauto_controller/cmd_vel` | **`/controller/cmd_vel`** (`geometry_msgs/msg/Twist`), ~24 Hz, worst gap 122 ms |
| IMU | registered, no messages | **`/imu` streams at 72 Hz** |
| Lidar | no LaserScan topic | **`/scan` at 12 Hz**; mounted rotated 180° (`lidar_frame` yaw = 180°) |
| SLAM | not mentioned | `/map` at 5 Hz; pose via **TF `map → odom → base_footprint`** (`/pose` fired only twice) |
| Odometry | `/odom` ~30 Hz | `/odom` 30 Hz and `/odom_raw` 45 Hz both **echo the commanded speed** (they reach a step within one sample), so neither is evidence of real motion |
| Battery | units unverified | `/ros_robot_controller/battery` is mV: 11.86–11.88 V |

The wheel frame names (`wheel_left_front_link`, …) match neither description package in
`Robot_Description files/`, so this robot needs its own URDF if we want it in Isaac.

## Measured values

| Quantity | Value | How it was measured | Used for |
|---|---|---|---|
| Wheelbase | **0.195 m** | wheel axle positions in the robot's static TF | `vehicle.wheelbase` |
| Track width | 0.172 m | same | Stage 2 mecanum model |
| Wheel radius | 0.045 m | wheel axle height in static TF | – |
| Footprint | links reach 0.135 m from the centre, plus the wheels | static TF | `vehicle.radius` stays 0.20 m (conservative) |
| Command → response | half of a commanded change after **0.30 s** (median of 8 steps) | IMU gyro for turns; integrated IMU accelerometer for forward (noisy) | **`vehicle.t_act` = 0.30** (was 0.10) |
| Turn starts | 10 % / 50 % / 90 % at 0.19–0.28 / 0.30–0.37 / 0.58–0.68 s | IMU gyro | – |
| Turn stops | 50 % / 90 % at 0.13–0.15 / 0.17 s | IMU gyro | – |
| Turn-rate tracking | 0.284–0.290 rad/s for 0.30 commanded (95–97 %) | IMU gyro, steady state | – |
| Forward travel | 31.1–31.2 cm for 32 cm commanded (97 %) | lidar range to the wall ahead | – |
| Travel after a stop command at 0.08 m/s | about 3 cm | lidar range at the command vs. settled | consistent with `t_act` ≈ 0.3–0.35 s |

### Nov 8 speed and hard-stop test (run `0925`)

Nirmal's analysis and ours (`hwid.report` plus IMU integration) agree on speed and travel.
Where they differ, we use the more conservative number.

| Quantity | 0.2 m/s | 0.3 m/s | 0.5 m/s | Source | Used for |
|---|---:|---:|---:|---|---|
| Steady speed reached | 0.201 | 0.307 | 0.523 m/s | lidar (Nirmal) | **`v_max` = 0.5** (highest tested) |
| Peak speed (overshoot) | 0.26 | 0.35 | 0.53 m/s | lidar (Nirmal) | – |
| Mean acceleration, step start | 1.13 | 1.17 | 1.13 m/s² | lidar (Nirmal) | `a_max` = 1.0 stays below what the robot can do |
| Half of the commanded change, starts | – | 0.32 s | 0.32 s | IMU (ours); Nirmal: 0.21–0.25 s | **`t_act` = 0.30** confirmed |
| Half of the commanded change, stops | – | 0.28 s | 0.29 s | IMU (ours); Nirmal: 0.19–0.23 s | same |
| Braking starts after stop command | 0.17 s | 0.17 s | 0.16 s | IMU (Nirmal) | – |
| Travel from stop command to rest | 5.2 cm | 8.0 cm | 12.9 cm | lidar (ours); Nirmal: 4.4 / 6.6 / 9.7 cm | check of the stopping model below |
| Mean deceleration once braking starts | **0.82** | 1.94 | 2.88 m/s² | IMU, 90 % → 10 % of speed (ours) | **`a_brake` = 0.8** |
| Peak deceleration | 1.4 | 2.5 | **3.7** m/s² | IMU (ours); Nirmal: 1.3 / 2.2 / 3.3 | **`a_bound` = 3.7** |

**Why these values.**
- `a_brake` is the braking a car can always count on. The robot brakes softest at low
  speed, so it is the 0.2 m/s value.
- With `t_act` = 0.30 s, the stack's stopping model `v·t_act + v²/(2·a_brake)` gives 8.5 /
  14.6 / 30.6 cm. That is above the measured 5.2 / 8.0 / 12.9 cm at every speed.
- Nirmal's "effective deceleration" (0.46 / 0.71 / 1.42 m/s²) folds the reaction delay into
  the deceleration. Our model already counts that delay through `t_act`, so using it for
  `a_brake` would count the delay twice.
- `a_bound` is new. In a hard stop the robot decelerates at up to 3.7 m/s², much harder
  than the 1.0 m/s² peers used to assume when dead-reckoning it. Peers now use
  `max(a_max, a_brake, a_bound)` in `r(τ)`.
- `hw_adapter` rate-limits speed setpoints (up at `a_max`, down at `a_bound`) so the stack
  itself never sends a step. E-stop and watchdog stops still go to zero at once.

### Network (Nov 8, robot → Wi-Fi router, 2 × 1200 pings)

| Lost | Median RTT | 95 % | 99 % | Max |
|---:|---:|---:|---:|---:|
| 0 of 2400 | 2.4 ms | 51.4 ms | 55.3 ms | 95.1 ms |

`config/traces/wifi_jetauto_20261108.txt` holds all 2400 RTTs in seconds. The sweeps use
each RTT as a **one-way car-to-car delay** (`delay: trace:...`). That is conservative,
because a car-to-car message crosses two Wi-Fi legs of about half an RTT each. These pings
went to the router, not to a laptop. A laptop on Ethernet behind the router adds well
under a millisecond.

### Why `t_act` = 0.30 s

`t_act` is how far ahead a car predicts its own state before the safety filter runs. The
robot reaches half of a commanded change 0.27–0.38 s after the command for forward
starts and stops, and 0.30–0.37 s for turn starts. Turn stops are faster (0.13–0.15 s).
Underestimating the delay is the unsafe direction when braking, so we take the median
over all steps, 0.30 s. At 20 Hz that is 6 control steps of commands in flight.

## Answered Nov 11 (`jetauto_recordings/robot_setup/README.md` on `jetauto-recordings`)

- **Pose:** `ros1_relay.py` now forwards Hiwonder's `/tf` (`odom → base_footprint`, EKF),
  and `relay_slam.sh` runs slam_toolbox in ROS 2 for `map → odom`. `map → base_footprint`
  resolved in 4 773 of 4 797 lookups over 25 s. The map origin is the robot's pose when SLAM
  starts. Heading drifts ~3°/min while parked, and SLAM corrects it once the robot moves.
- **ROS:** our side runs **Humble** in a container on the Jetson, the same version our
  nodes are tested on. Hiwonder's stack is ROS 1 Melodic.
- **Clock:** chrony (`makestep 1.0 3`) replaced systemd-timesyncd, so the clock is within
  0.05–3.4 ms of true time and no longer steps mid-run. `network.clock_eps` = 0.007 s
  (two machines, each within 3.4 ms).

## Still open

1. **Robot description.** `Robot_Description files/Shaili's_Robot` is Hiwonder's
   **JetAcker** (Ackermann steering, wheelbase 0.213 m, track 0.183 m, wheel radius
   0.050 m). It does not match this robot's TF: a mecanum JetAuto with wheelbase 0.195 m,
   track 0.172 m, wheel radius 0.045 m, and screen, mic and speaker links. The JetAuto's
   `jetauto_description` is on the Jetson in Hiwonder's ROS 1 workspace (it feeds
   `/tf_static`). It is needed only for Isaac visuals; the coordination stack never reads
   a URDF.
2. **chrony on the laptop** (same configuration) before ghosts run on a second machine.
3. *(Optional)* A ping from the Jetson to the laptop instead of the router.
