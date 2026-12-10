#!/bin/bash
# Fallback driving with the keyboard (i/j/k/l etc.). Shift+J/L strafes.
source "$(dirname "$0")/env.sh"
node_running odom_publisher || { ros2 launch controller controller.launch.py & sleep 6; }
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=controller/cmd_vel
