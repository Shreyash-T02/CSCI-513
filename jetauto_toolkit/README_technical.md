# JetAuto Toolkit

Everything here lives on the robot's **1 TB SSD**:

- **Inside Docker:** `~/jetauto_toolkit`
- **On the robot desktop (host):** `~/docker/tmp/jetauto_toolkit`

## Quick start (VS Code)

Press **Ctrl+Shift+B** to get the task menu:

| Task | What it does |
|---|---|
| **1. SLAM: start mapping** | Starts the motors, odometry, IMU, lidar, slam_toolbox and **RViz** |
| **2. Drive: pygame app** | Opens the driving window (Xbox controller or keyboard) |
| **3. SLAM: save map** | Saves the map to `maps/` and to `ros2_ws/src/slam/maps/` |
| **4. Localize + navigate** | Loads a saved map, then runs AMCL localization, Nav2 and RViz |
| Topics: health check | Shows the rate of each important topic, plus the battery |
| **STOP ALL** | Emergency stop: zero velocity, then stops every ROS process |

You can also open a terminal (**Ctrl+`**) and run the scripts directly, e.g. `scripts/slam_start.sh`.

## Making a map (SLAM)

1. **Charge the robot.** Check the battery with *Topics: health check*: about 11–12.6 V is good; charge below about 10.5 V.
2. **Run task 1.** RViz opens and shows the lidar points and the map growing.
3. **Run task 2** and drive **slowly** around the room:
   - **Xbox controller:** hold **LB** and use the sticks.
   - **Keyboard:** click the pygame window, then use **W A S D** to move and **Q E** to rotate.

   Close loops (come back to where you started) for a cleaner map.
4. **Run task 3** and give the map a name, e.g. `lab_room`.
5. **Run STOP ALL.**

## Localization and navigation on a saved map

1. **Run task 4** with the map name.
2. In RViz, click **2D Pose Estimate**, then click-drag where the robot really is and which way it faces. The green particle cloud should tighten as the robot moves.
3. Click **Nav2 Goal**, then click-drag the destination. The robot drives there.
4. You can drive manually at any time with task 2. Releasing **LB** stops the robot.

## Pygame driver controls

| Input | Action |
|---|---|
| **LB** (hold) | Deadman: the robot only moves while this is held |
| Left stick | Forward/back, and strafe sideways (mecanum wheels) |
| Right stick | Rotate |
| **RB** | Turbo (x2) |
| **W/S, A/D, Q/E** | Keyboard drive, strafe, rotate |
| **Space** | Stop |
| **Esc** | Quit (also stops the robot) |

Default speed is 0.25 m/s, max 0.5 m/s with turbo. Change it with `scripts/drive_pygame.sh --max-linear 0.15`.

The window shows the battery, the nearest obstacle (from the lidar) and the odometry position.

## Important topics

| Topic | Type | Rate | Meaning |
|---|---|---|---|
| `/scan` | sensor_msgs/LaserScan | ~12 Hz | Filtered lidar scan (RPLidar A1; raw data is on `/scan_raw`) |
| `/odom` | nav_msgs/Odometry | ~30 Hz | Fused odometry (EKF: wheels + IMU) |
| `/odom_raw` | nav_msgs/Odometry | ~47 Hz | Wheel odometry only |
| `/odom_rf2o` | nav_msgs/Odometry | | Lidar-based odometry |
| `/imu`, `/imu_corrected` | sensor_msgs/Imu | | IMU (raw IMU data is on `/ros_robot_controller/imu_raw`) |
| `/map` | nav_msgs/OccupancyGrid | ~5 Hz while mapping | The SLAM map |
| `/pose` | geometry_msgs/PoseWithCovarianceStamped | | slam_toolbox's robot pose |
| `/amcl_pose` | geometry_msgs/PoseWithCovarianceStamped | | Localization pose (navigation mode) |
| `/controller/cmd_vel` | geometry_msgs/Twist | | **Drive commands go here** (x/y in m/s, z in rad/s) |
| `/cmd_vel` | geometry_msgs/Twist | | Nav2 output (gets relayed to the controller) |
| `/tf`, `/tf_static` | tf2_msgs/TFMessage | ~90 Hz | Frames: `map -> odom -> base_footprint -> lidar_frame` |
| `/ros_robot_controller/battery` | std_msgs/UInt16 | | Battery in millivolts |
| `/ros_robot_controller/set_buzzer` | BuzzerState | | Buzzer |

Inspect any topic with `ros2 topic echo /scan --once`, or watch its rate with `ros2 topic hz /odom`.

## Troubleshooting

- **The lidar error `80008004`:** `/dev/lidar` is missing. Every script now recreates it automatically, but you can also run `sudo ln -sf ttyUSB1 /dev/lidar`.
- **`ros2` not found or errors:** run `source scripts/env.sh` first. The VS Code tasks do this automatically.
- **No controller in the pygame window:** pair the Xbox pad over Bluetooth on the robot's desktop, then restart task 2.
- **The robot won't move:** check that the battery is above 10.5 V, the power switch is on, and **LB** is held.
