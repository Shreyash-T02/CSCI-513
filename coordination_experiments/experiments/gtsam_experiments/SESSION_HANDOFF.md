# Session handoff — November 11, 2026

For the newer CBF/MuJoCo work and the current resume point, read
[`../SESSION_HANDOFF.md`](../SESSION_HANDOFF.md) (November 14).

## User objective

Test GTSAM on a friend's mecanum JetAuto, keep the experiment in a separate
folder that is easy to push to this repository, and check it in simulation before
hardware testing. The user plans to resume tomorrow.

## Implemented

All experiment code is in `gtsam_experiments/`; the root README links to it.
Nothing has been committed or pushed during this session.

- `pose_graph.py`: offline planar graph demo and relative-pose CSV optimizer.
- `bag_tools.py`: offline ROS bag inspection and lidar/IMU/TF/odometry export.
- `hardware_core.py`: ROS-free point-to-line lidar ICP, sensor transformations,
  stationary gyro-bias calibration, gyro yaw integration, and GTSAM iSAM2 fusion.
  Supports sideways mecanum motion. Rejects poor geometry, missing IMU coverage,
  implausible motion, and long tracking gaps. No loop closure/relocalization.
- `live_node.py`: standalone ROS 2 Humble node subscribing to `/scan`, `/imu`,
  and TF; publishes `/gtsam/odom`, `/gtsam/path`, `/gtsam/status`, and saves logs.
  Does not publish drive commands or TF. Output frame is `gtsam_odom`.
- `jetauto.yaml`: runtime settings, including 4-second stationary calibration.
- `setup_hardware.sh`: separate `.venv-ros`; wheel mode for x86_64 or source
  build of upstream GTSAM tag `4.2` for Jetson ARM.
- `run_hardware.sh`: launches the live node using its configuration.
- `synthetic_sensors.py`: simulated room laser scans and known robot motion.
- `ros_smoke_test.py`: synthetic ROS sensors/TF exercise the actual live node
  and compare its output against known motion.
- `replay_hardware.py`: offline replay through the hardware estimator; uses
  recorded static TF or explicitly supplied sensor extrinsics.
- `test_hardware_core.py`, `test_pose_graph.py`: 17 tests in total.
- `HARDWARE.md`: setup, live test, RViz, recording, replay, and troubleshooting.
- Requirements files pin the offline and hardware dependencies. Local virtual
  environments, `.build/`, recordings in `data/`, and `results/` are ignored.

## Verified locally

- All 17 experiment tests pass under Python 3.10 on Linux x86_64.
- The simulated ray-cast lidar + gyro + ICP + GTSAM trajectory test passes.
  This was rerun successfully immediately before saving the session.
- Offline GTSAM demo runs; synthetic position RMSE with its supplied loop
  constraint decreases from approximately 0.103 m to 0.019 m (seed 7).
- Existing JetAuto `0925` bag exports 1,881 IMU and 479 lidar samples.
- Lidar-only replay of that bag accepts 149 poses and rejects 11 nonconvergent
  ICP updates. This is not a ground-truth accuracy or live performance claim.
- Python/shell syntax checks, dependency checks, and `git diff --check` passed.

## Not yet verified

- ROS smoke test, live ROS message flow, and onboard runtime.
- Jetson ARM source compilation and installation.
- Real lidar/gyro fusion accuracy, calibrated noise models, or safety integration.
- Gazebo/Isaac integration: not implemented. The current simulation is a small
  ray-cast sensor fixture, not a robot dynamics/physics simulator.

This workspace has no `/opt/ros` installation. Docker CLI exists, but access to
the Docker daemon failed, including an escalated image-list attempt. Do not claim
the ROS node or ARM source build has been executed successfully.

## Robot-specific facts

- The actual HIL robot is a mecanum JetAuto, with ROS 1 Melodic on its host and
  the team's ROS 2 Humble environment in a container.
- The repo's URDF packages describe JetAcker and MentorPi, not this JetAuto.
  Their sensor placement must not be substituted for the JetAuto's live TF.
- The existing relay forwards sensor TF. Measured JetAuto lidar placement is
  about x=0.096 m and yaw=180 degrees; live TF is authoritative.
- Setup notes report gyro bias around 0.001 rad/s and command-derived odometry.
  The estimator calibrates gyro bias and does not fuse commanded wheel odometry.
- The old speed-test bags lack TF and do not establish a stationary startup
  period, so they cannot validate the full gyro-fusion workflow as recorded.
- Robot setup details: `jetauto_recordings/robot_setup/README.md`.

## Commands to resume

From the repository root:

```bash
cd gtsam_experiments
.venv/bin/python -m unittest discover -s . -p 'test_*.py' -v
```

On the JetAuto, inside the Humble container, with the normal relay/sensors running:

```bash
source ~/jetauto_toolkit/scripts/env.sh
cd /path/to/CSCI-513/gtsam_experiments
bash setup_hardware.sh source
bash run_hardware.sh
```

Keep the robot stationary until status reports `tracking`, then use existing
teleop slowly. Follow `HARDWARE.md` for prerequisite packages and recording.

For the ROS simulation check after setting up `.venv-ros`:

```bash
export LD_LIBRARY_PATH="$PWD/.venv-ros/lib:${LD_LIBRARY_PATH:-}"
ROS_DOMAIN_ID=77 .venv-ros/bin/python ros_smoke_test.py
```

## Suggested next step

Run the supplied ROS smoke test in an accessible Humble environment before
hardware testing. If the user wants richer simulation, add Gazebo integration
with appropriate JetAuto geometry, sensors, and ground truth; this has only been
discussed as an option and has not yet been requested as implementation work.

Review Git status before staging: the experiment folder is currently untracked,
and the root README is modified. Existing session work should be preserved.
Git commit/push commands are documented in the experiment README; the user has
asked for easy publication, but no commit or push has been performed.
