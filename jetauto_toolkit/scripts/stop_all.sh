#!/bin/bash
# Emergency stop: zero velocity, then stop every ROS 2 process in this container.
# Matches on process names (not full command lines) so it never kills the shell
# or VS Code terminal that called it.
source "$(dirname "$0")/env.sh"
timeout 3 ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
me=$$
pids() {
    ps -eo pid=,args= | awk -v me="$me" '
      $1 == me { next }
      $2 ~ /\/ros2$/ && ($3 == "launch" || $3 == "run") { print $1; next }
      $2 ~ /(_node|_publisher|_controller|_manager|_container|_filter_chain|rviz2|slam_toolbox|ekf_|imu_|joystick_control|init_pose|servo_manager|rtabmap)/ { print $1; next }
      $2 ~ /python3$/ && $3 ~ /(xbox_teleop|drive_pygame|waypoints|astra_bridge|dashboard\/server|speed_test)\.py|\/lib\/[a-z_]+\/[a-z_]+$/ { print $1 }'
}
p=$(pids); [ -n "$p" ] && kill -INT $p 2>/dev/null
for i in 1 2 3 4 5 6; do [ -z "$(pids)" ] && break; sleep 1; done
p=$(pids); [ -n "$p" ] && kill -TERM $p 2>/dev/null; sleep 2
p=$(pids); [ -n "$p" ] && kill -KILL $p 2>/dev/null
ros2 daemon stop >/dev/null 2>&1
echo "All ROS processes stopped."
