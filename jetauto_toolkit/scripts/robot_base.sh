#!/bin/bash
# Motor controller + odometry + IMU only (no lidar/camera). Needed for driving.
source "$(dirname "$0")/env.sh"
exec ros2 launch controller controller.launch.py
