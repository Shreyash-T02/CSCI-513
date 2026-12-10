#!/bin/bash
# Step 1 of mapping: start robot + lidar + slam_toolbox (+ RViz on the robot screen).
# Then drive slowly around the room with teleop_xbox.sh, then run save_map.sh.
source "$(dirname "$0")/env.sh"
trap 'kill -INT $(jobs -p) 2>/dev/null; wait' INT TERM EXIT
ros2 launch slam slam.launch.py &
sleep 12
[ "${NO_RVIZ:-0}" = 1 ] || ros2 launch slam rviz_slam.launch.py &
wait
