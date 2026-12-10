#!/bin/bash
# Starts the lidar (unless already running) and reports scan rate + valid points.
source "$(dirname "$0")/env.sh"
echo "LIDAR_TYPE=$LIDAR_TYPE  /dev/lidar -> $(readlink /dev/lidar)"
started=0
if ! node_running sllidar_node; then
    ros2 launch peripherals lidar.launch.py >/tmp/lidar_check.log 2>&1 &
    started=$!; sleep 8
fi
timeout 6 ros2 topic hz /scan | head -3
echo -n "valid points in one scan: "
timeout 5 ros2 topic echo /scan --once --field ranges | tr -d '[]' | tr , '\n' | grep -vc inf
[ $started -ne 0 ] && kill -INT $started && echo "(lidar stopped)"
