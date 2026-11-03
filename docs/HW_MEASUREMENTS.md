# Hardware measurements (HIL robot)

What we know about the real robot, where each number comes from, and what is still
missing. Reproduce any of it with:

```bash
python -m hwid.report <bag folder or .db3> [--json out.json]
```

`hwid` reads rosbag2 sqlite files directly, so no ROS install is needed.

## Sources

| Date | Source | From | Contents |
|---|---|---|---|
| Nov 1, 2026 | WhatsApp video, 27 s | Nirmal | robot driving by teleop: mecanum wheels, depth camera, Jetson |
| Nov 3, 2026 | `slow_drive_20261103_0455` bag, 36.4 s, 10 146 messages | Nirmal | scripted slow test: turn ±0.3 rad/s for 5 s each, then 0.08 m/s forward and back for 4 s each |

The bag is not committed (9.3 MiB). Ask Nirmal or Shaili for a copy.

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

### Why `t_act` = 0.30 s

`t_act` is how far ahead a car predicts its own state before the safety filter runs. The
robot reaches half of a commanded change 0.27–0.38 s after the command for forward
starts and stops, and 0.30–0.37 s for turn starts. Turn stops are faster (0.13–0.15 s).
Underestimating the delay is the unsafe direction when braking, so we take the median
over all steps, 0.30 s. At 20 Hz that is 6 control steps of commands in flight.

## Not measured yet (ask Nirmal)

1. **Top speed `v_max`.** The bag only commands 0.08 m/s.
2. **`a_max` and `a_brake`.** These need starts to full speed and hard stops from speed, ideally at 0.2, 0.3 and 0.5 m/s.
3. **Network latency and loss.** Ping between the Jetson and the laptop for ~2 min (`ping -c 1200 -i 0.1 <ip>`), or a ROS 2 echo test. This sets `network.tau_max` and gives the trace for the fastsim channel.
4. **Clock offset ε.** `chronyc tracking` on the Jetson once chrony is set up.
5. **Robot description.** The URDF or xacro package for this robot, for Isaac.
6. **E-stop.** Which button or topic stops the robot.
