#!/bin/bash
# Live health check of the important topics (rates + battery). Run while SLAM/nav is up.
source "$(dirname "$0")/env.sh"
echo "== nodes"; ros2 node list
echo; echo "== rates (Hz)"
for t in /scan /odom /odom_raw /imu /map /tf /controller/cmd_vel /amcl_pose; do
    if ros2 topic list | grep -qx "$t"; then
        r=$(timeout 5 ros2 topic hz "$t" 2>/dev/null | grep -m1 'average rate' | awk '{print $3}')
        printf '  %-22s %s\n' "$t" "${r:-no messages in 5 s}"
    fi
done
b=$(timeout 4 ros2 topic echo --once /ros_robot_controller/battery --field data 2>/dev/null | head -1)
[ -n "$b" ] && echo && echo "battery: $(awk "BEGIN{printf \"%.2f V\", $b/1000}")  (charge below ~10.5 V)"
