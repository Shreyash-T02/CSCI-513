# JetAuto team handoff — ROS channels and integration starting point

> **Update, Nov 3, 2026:** Nirmal's `slow_drive` bag shows the robot runs **ROS 2**, the
> velocity command is **`/controller/cmd_vel`**, the IMU and a lidar (`/scan`) stream, and
> the pose comes from TF. Where this file disagrees, [docs/HW_MEASUREMENTS.md](docs/HW_MEASUREMENTS.md)
> is current. The rest of this file is kept as the original snapshot.

Prepared from Nirmal's shared topic inventory and prior sensor checks. This is enough to begin channel mapping and adapter scaffolding. It is not a recorded sensor dataset or a completed interface specification.

## What is ready now

- **76 unique topic names and 40 message types** extracted from the pasted published/subscribed topic lists. The complete machine-readable inventory is in `jetauto_topic_inventory.json`.
- Reported working streams: **RGB ~21 Hz, depth ~62 Hz, odometry ~30 Hz**. These are approximate earlier observations, not performance guarantees.
- The inspected environment is **ROS 1 Melodic / Python 2.7 on Jetson**. Treat any separate ROS 2 Humble environment as unverified.
- Camera setup: **AstraProPlus**. A1 LiDAR is configured, but no LaserScan topic appears in the supplied inventory.
- No raw message payloads, full custom message definitions, node inventory, or verified ROS bag have been supplied with this handoff.

A registered publisher means the topic was advertised. It does not establish that messages arrived. Publisher/subscriber counts below describe the pasted snapshot only.

## Main interfaces

| Purpose | Exact topic | ROS message type | Evidence / status |
|---|---|---|---|
| RGB image | `/astra_cam/rgb/image_raw` | `sensor_msgs/Image` | Streaming reported, ~21 Hz |
| Depth image | `/astra_cam/depth/image_raw` | `sensor_msgs/Image` | Streaming reported, ~62 Hz |
| Odometry | `/odom` | `nav_msgs/Odometry` | Streaming reported, ~30 Hz; estimated motion |
| Raw odometry | `/odom_raw` | `nav_msgs/Odometry` | Registered; live data unverified |
| Raw IMU | `/ros_robot_controller/imu_raw` | `sensor_msgs/Imu` | Registered; no messages reported |
| Corrected IMU | `/imu_corrected` | `sensor_msgs/Imu` | Registered; no messages reported |
| IMU | `/imu` | `sensor_msgs/Imu` | Registered; no messages reported |
| Infrared image | `/astra_cam/ir/image_raw` | `sensor_msgs/Image` | Registered; live data unverified |
| Point cloud | `/astra_cam/depth/points` | `sensor_msgs/PointCloud2` | Registered; live data unverified |
| RGB calibration | `/astra_cam/rgb/camera_info` | `sensor_msgs/CameraInfo` | Registered; values unverified |
| Depth calibration | `/astra_cam/depth/camera_info` | `sensor_msgs/CameraInfo` | Registered; values unverified |
| IR calibration | `/astra_cam/ir/camera_info` | `sensor_msgs/CameraInfo` | Registered; values unverified |
| Transforms | `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | Registered; frame tree unverified |
| Joint states | `/joint_states` | `sensor_msgs/JointState` | Registered; joint identities/values unverified |
| Battery reading | `/ros_robot_controller/battery` | `std_msgs/UInt16` | Registered; units/scaling and values unverified |
| Diagnostics | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | Registered; live data unverified |
| Velocity command | `/jetauto_controller/cmd_vel` | `geometry_msgs/Twist` | 5 publishers, 1 subscriber registered; requested motion |
| Alternate velocity input | `/cmd_vel` | `geometry_msgs/Twist` | 0 publishers, 1 subscriber in supplied snapshot; routing unverified |
| Motor command | `/ros_robot_controller/set_motor` | `ros_robot_controller/MotorsState` | 1 publisher, 1 subscriber; custom definition still needed |

**Do not treat motor commands as measured speed, PWM or encoder feedback.** No per-wheel current, voltage, RPM, encoder or PWM feedback stream has been confirmed. A battery channel does not establish per-wheel voltage telemetry. Servo-state channels exist, but do not prove wheel feedback.

Compressed and Theora image transports are also listed. Their registration does not prove valid compressed payloads or that every advertised transport works. Use the confirmed raw image topics as the initial mapping targets.

## Work the team can start immediately

| Work area | Start now | Evidence needed before completion |
|---|---|---|
| Communication / Protobuf | Map RGB, depth and odometry to proposed payload families; reserve optional IMU/LiDAR support; separate telemetry from commands | Actual message definitions and payloads; agreement on field semantics |
| Robot adapter | Scaffold topic subscriptions using the exact names/types above; make topic names configurable | ROS 1 runtime access, custom packages and sample data |
| Perception | Prepare separate RGB/depth ingestion paths and calibration inputs | Image encoding, dimensions, depth units, calibration and alignment |
| Localization | Prepare odometry and transform ingestion; handle unavailable IMU/LiDAR explicitly | Actual frame IDs/tree, timestamp behavior, covariances and odometry provenance |
| Simulation | Draft a common interface for real and simulated observations | Confirmed units, frames and schema; motion characteristics later |
| Dataset / QA | Define checks for topic presence, message counts, timestamps and missing streams | A verified bag and its `rosbag info` output |

These are proposed starting tasks, not assigned owners. Missing streams should remain unavailable in the interface; do not silently replace missing measurements with zero-valued sensor data.

## Proposed interface decisions to agree on

This section is a design starting point, not a claim about the robot's current implementation.

- Keep source topic and ROS type in the channel mapping.
- Preserve source timestamps and frame information where available. Record adapter receipt time separately if needed.
- Preserve image metadata and binary payloads. Confirm encoding and depth scale before interpreting pixels.
- Preserve uncertainty/covariance and coordinate-frame semantics for odometry and IMU.
- Represent availability separately from numeric readings so “not received” cannot be confused with a real zero.
- Keep command messages separate from measured telemetry. Defer custom motor-field mapping until its actual definition is available.
- Agree on schema versioning and distinguish robot data from synthetic test fixtures.
- Plan the boundary from the confirmed ROS 1 environment to the team's chosen runtime. Do not assume ROS 2 subscribers or bag tooling directly consume this ROS 1 system.

No invented sensor values or guessed custom message fields are included in this package.

## Outstanding hardware/data items

1. Export expanded definitions, especially `ros_robot_controller/MotorsState` and other custom types. The inventory contains type names, not full definitions.
2. Provide small real samples, camera calibration, frame tree and node/publisher connections.
3. Record and verify a stationary ~30-second ROS 1 bag, including RGB, depth, odometry and available calibration/transforms. Share its topic counts and duration.
4. Investigate the silent IMU topics and identify whether a LiDAR driver produces a scan stream.
5. Confirm battery units and whether actual wheel/motor telemetry exists.
6. Run maximum-speed and braking-distance tests later in a supervised controlled area. A stationary recording does not establish those results.

The separate collection `README.md` has read-only inspection, recording and transfer instructions. No movement tests have been performed as part of preparing this handoff. Do not replay recorded command traffic into the live robot.

## Package contents and provenance

- `TEAM_HANDOFF.md`: this summary, proposed starting work and full topic table.
- `jetauto_topic_inventory.json`: all extracted topic/type pairs, registration counts and known stream status.
- `README.md`: collection, verification, transfer and offline instructions.

Source: user-pasted `rostopic list -v` output in “Connect NoMachine Mac,” plus the earlier reported rate/IMU checks and user-confirmed setup. No fresh connection to the robot was made. Exact snapshot time was not supplied. Counts are not a current health check. Zero in the JSON means no registration entry in that section of the supplied snapshot.

## Complete supplied topic inventory

P = registered publishers; S = registered subscribers. “Unverified” means no live-message result was supplied.

| Topic | ROS type | P | S | Live status |
|---|---|---:|---:|---|
| `/astra_cam/ir/image_raw/compressedDepth/parameter_updates` | `dynamic_reconfigure/Config` | 1 | 0 | Unverified |
| `/astra_cam/rgb/image_raw/theora` | `theora_image_transport/Packet` | 1 | 0 | Unverified |
| `/astra_cam/ir/image_raw/compressed/parameter_updates` | `dynamic_reconfigure/Config` | 1 | 0 | Unverified |
| `/astra_cam/depth/image_raw/theora/parameter_descriptions` | `dynamic_reconfigure/ConfigDescription` | 1 | 0 | Unverified |
| `/line_following/image_result` | `sensor_msgs/Image` | 1 | 0 | Unverified |
| `/tf` | `tf2_msgs/TFMessage` | 4 | 1 | Unverified |
| `/astra_cam/depth/image_raw/compressed/parameter_updates` | `dynamic_reconfigure/Config` | 1 | 0 | Unverified |
| `/astra_cam/ir/image_raw/compressedDepth` | `sensor_msgs/CompressedImage` | 1 | 0 | Unverified |
| `/odom` | `nav_msgs/Odometry` | 1 | 0 | Reported ~30 Hz |
| `/ActionGroupRunner/result` | `hiwonder_servo_msgs/ActionGroupRunnerActionResult` | 1 | 0 | Unverified |
| `/astra_cam/rgb/image_raw/compressedDepth/parameter_updates` | `dynamic_reconfigure/Config` | 1 | 0 | Unverified |
| `/astra_cam/rgb/image_raw/compressedDepth` | `sensor_msgs/CompressedImage` | 1 | 0 | Unverified |
| `/ActionGroupRunner/feedback` | `hiwonder_servo_msgs/ActionGroupRunnerActionFeedback` | 1 | 0 | Unverified |
| `/client_count` | `std_msgs/Int32` | 1 | 0 | Unverified |
| `/astra_cam/depth/image_raw/compressedDepth/parameter_descriptions` | `dynamic_reconfigure/ConfigDescription` | 1 | 0 | Unverified |
| `/astra_cam/depth/image_raw/theora/parameter_updates` | `dynamic_reconfigure/Config` | 1 | 0 | Unverified |
| `/imu_corrected` | `sensor_msgs/Imu` | 1 | 1 | No messages reported |
| `/astra_cam/rgb/image_raw/compressedDepth/parameter_descriptions` | `dynamic_reconfigure/ConfigDescription` | 1 | 0 | Unverified |
| `/jetauto_controller/cmd_vel` | `geometry_msgs/Twist` | 5 | 1 | Unverified |
| `/ros_robot_controller/imu_raw` | `sensor_msgs/Imu` | 1 | 1 | No messages reported |
| `/astra_cam/ir/image_raw/compressed` | `sensor_msgs/CompressedImage` | 1 | 0 | Unverified |
| `/ros_robot_controller/set_motor` | `ros_robot_controller/MotorsState` | 1 | 1 | Unverified |
| `/tf_static` | `tf2_msgs/TFMessage` | 5 | 1 | Unverified |
| `/imu` | `sensor_msgs/Imu` | 1 | 1 | No messages reported |
| `/astra_cam/rgb/image_raw/compressed/parameter_updates` | `dynamic_reconfigure/Config` | 1 | 0 | Unverified |
| `/astra_cam/ir/camera_info` | `sensor_msgs/CameraInfo` | 1 | 0 | Unverified |
| `/astra_cam/depth/image_raw` | `sensor_msgs/Image` | 1 | 0 | Reported ~62 Hz |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 | 0 | Unverified |
| `/astra_cam/depth/image_raw/compressed` | `sensor_msgs/CompressedImage` | 1 | 0 | Unverified |
| `/joint1_controller/state` | `hiwonder_servo_msgs/JointState` | 1 | 1 | Unverified |
| `/astra_cam/depth/image_raw/compressedDepth` | `sensor_msgs/CompressedImage` | 1 | 0 | Unverified |
| `/astra_cam/rgb/image_raw/theora/parameter_descriptions` | `dynamic_reconfigure/ConfigDescription` | 1 | 0 | Unverified |
| `/joint_states` | `sensor_msgs/JointState` | 1 | 1 | Unverified |
| `/rosout` | `rosgraph_msgs/Log` | 22 | 1 | Unverified |
| `/astra_cam/ir/image_raw` | `sensor_msgs/Image` | 1 | 0 | Unverified |
| `/ros_robot_controller/set_buzzer` | `ros_robot_controller/BuzzerState` | 1 | 1 | Unverified |
| `/astra_cam/rgb/image_raw` | `sensor_msgs/Image` | 1 | 0 | Reported ~21 Hz |
| `/odom_raw` | `nav_msgs/Odometry` | 1 | 1 | Unverified |
| `/rosout_agg` | `rosgraph_msgs/Log` | 1 | 0 | Unverified |
| `/servo_controllers/port_id_1/multi_id_pos_dur` | `hiwonder_servo_msgs/MultiRawIdPosDur` | 2 | 1 | Unverified |
| `/ros_robot_controller/joy` | `sensor_msgs/Joy` | 1 | 1 | Unverified |
| `/astra_cam/depth/camera_info` | `sensor_msgs/CameraInfo` | 1 | 0 | Unverified |
| `/astra_cam/rgb/image_raw/compressed` | `sensor_msgs/CompressedImage` | 1 | 0 | Unverified |
| `/connected_clients` | `rosbridge_msgs/ConnectedClients` | 1 | 0 | Unverified |
| `/astra_cam/ir/image_raw/theora/parameter_updates` | `dynamic_reconfigure/Config` | 1 | 0 | Unverified |
| `/set_pose` | `geometry_msgs/PoseWithCovarianceStamped` | 1 | 1 | Unverified |
| `/astra_cam/depth/image_raw/theora` | `theora_image_transport/Packet` | 1 | 0 | Unverified |
| `/ros_robot_controller/sbus` | `ros_robot_controller/Sbus` | 1 | 0 | Unverified |
| `/object_tracking/image_result` | `sensor_msgs/Image` | 1 | 0 | Unverified |
| `/astra_cam/ir/image_raw/compressed/parameter_descriptions` | `dynamic_reconfigure/ConfigDescription` | 1 | 0 | Unverified |
| `/ActionGroupRunner/status` | `actionlib_msgs/GoalStatusArray` | 1 | 0 | Unverified |
| `/ar_app/image_result` | `sensor_msgs/Image` | 1 | 0 | Unverified |
| `/ros_robot_controller/button` | `ros_robot_controller/ButtonState` | 1 | 0 | Unverified |
| `/astra_cam/depth/image_raw/compressed/parameter_descriptions` | `dynamic_reconfigure/ConfigDescription` | 1 | 0 | Unverified |
| `/astra_cam/ir/image_raw/theora/parameter_descriptions` | `dynamic_reconfigure/ConfigDescription` | 1 | 0 | Unverified |
| `/astra_cam/depth/points` | `sensor_msgs/PointCloud2` | 1 | 0 | Unverified |
| `/servo_controllers/port_id_1/servo_states` | `hiwonder_servo_msgs/ServoStateList` | 1 | 1 | Unverified |
| `/astra_cam/ir/image_raw/compressedDepth/parameter_descriptions` | `dynamic_reconfigure/ConfigDescription` | 1 | 0 | Unverified |
| `/ros_robot_controller/bus_servo/set_state` | `ros_robot_controller/SetBusServoState` | 2 | 1 | Unverified |
| `/astra_cam/rgb/camera_info` | `sensor_msgs/CameraInfo` | 1 | 0 | Unverified |
| `/astra_cam/rgb/image_raw/compressed/parameter_descriptions` | `dynamic_reconfigure/ConfigDescription` | 1 | 0 | Unverified |
| `/astra_cam/rgb/image_raw/theora/parameter_updates` | `dynamic_reconfigure/Config` | 1 | 0 | Unverified |
| `/ros_robot_controller/battery` | `std_msgs/UInt16` | 1 | 0 | Unverified |
| `/astra_cam/depth/image_raw/compressedDepth/parameter_updates` | `dynamic_reconfigure/Config` | 1 | 0 | Unverified |
| `/astra_cam/ir/image_raw/theora` | `theora_image_transport/Packet` | 1 | 0 | Unverified |
| `/ros_robot_controller/pwm_servo/set_state` | `ros_robot_controller/SetPWMServoState` | 0 | 1 | Unverified |
| `/joint1_controller/command_duration` | `hiwonder_servo_msgs/CommandDuration` | 0 | 1 | Unverified |
| `/ActionGroupRunner/cancel` | `actionlib_msgs/GoalID` | 0 | 1 | Unverified |
| `/joint1_controller/command` | `std_msgs/Float64` | 0 | 1 | Unverified |
| `/ros_robot_controller/enable_reception` | `std_msgs/Bool` | 0 | 1 | Unverified |
| `/ros_robot_controller/set_oled` | `ros_robot_controller/OLEDState` | 0 | 1 | Unverified |
| `/cmd_vel` | `geometry_msgs/Twist` | 0 | 1 | Unverified |
| `/servo_controllers/port_id_1/id_pos_dur` | `hiwonder_servo_msgs/RawIdPosDur` | 0 | 1 | Unverified |
| `/ActionGroupRunner/goal` | `hiwonder_servo_msgs/ActionGroupRunnerActionGoal` | 0 | 1 | Unverified |
| `/set_odom` | `geometry_msgs/Pose2D` | 0 | 1 | Unverified |
| `/ros_robot_controller/set_led` | `ros_robot_controller/LedState` | 0 | 1 | Unverified |

