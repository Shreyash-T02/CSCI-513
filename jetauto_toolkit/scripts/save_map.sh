#!/bin/bash
# Step 2 of mapping: save the map being built (SLAM must be running).
# Usage: save_map.sh [name]   (default: map_YYYYmmdd_HHMM)
source "$(dirname "$0")/env.sh"
name="${1:-map_$(date +%Y%m%d_%H%M)}"
ros2 run nav2_map_server map_saver_cli -f "$MAPS_DIR/$name" --ros-args -p save_map_timeout:=10.0 || exit 1
mkdir -p "$TOOLKIT_MAPS" && cp "$MAPS_DIR/$name".{yaml,pgm} "$TOOLKIT_MAPS/"
echo; echo "Saved map '$name':"; ls -l "$MAPS_DIR/$name".* "$TOOLKIT_MAPS/$name".*
echo "Navigate on it with:  scripts/nav_start.sh $name"
