#!/bin/bash
# Navigate on a saved map. Usage: nav_start.sh [map_name]  (default: bedroom)
# In RViz: click "2D Pose Estimate" where the robot really is, then "Nav2 Goal".
source "$(dirname "$0")/env.sh"
map="${1:-bedroom}"
[ -f "$MAPS_DIR/$map.yaml" ] || { echo "No map $MAPS_DIR/$map.yaml. Maps:"; ls "$MAPS_DIR"/*.yaml; exit 1; }
trap 'kill -INT $(jobs -p) 2>/dev/null; wait' INT TERM EXIT
ros2 launch navigation navigation.launch.py map:="$map" &
sleep 15
[ "${NO_RVIZ:-0}" = 1 ] || ros2 launch navigation rviz_navigation.launch.py &
wait
