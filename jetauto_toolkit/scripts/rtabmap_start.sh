#!/bin/bash
# 3D mapping with RTAB-Map: motors + odometry + IMU, lidar, Astra depth camera (via the
# ROS 1 -> ROS 2 bridge) and RTAB-Map. Use instead of slam_start.sh, not alongside it.
#   ./rtabmap_start.sh           then drive (dashboard page or ./teleop_xbox.sh)
#   ./dashboard.sh rtabmap       the same plus the dashboard, in one command
# The map database is saved per run in CSCI-513/jetauto_recordings/rtabmap/.
# Settings: rtabmap/rtabmap.yaml, camera/astra_bridge.yaml. Ctrl+C stops everything.
source "$(dirname "$0")/env.sh"
if node_running odom_publisher; then
    echo "Robot software is already running. Run ./stop_all.sh first."
    exit 1
fi
pids=()
stop_children() { kill_tree "${pids[@]}"; wait; }
trap stop_children EXIT
trap 'exit 130' INT TERM

DB_DIR=$(realpath -m "$TOOLKIT/scripts/rtabmap/$(python3 -c "import yaml;print(yaml.safe_load(open('$TOOLKIT/scripts/rtabmap/rtabmap.yaml'))['database_dir'])")")
mkdir -p "$DB_DIR"
DB="$DB_DIR/shazam_$(date +%Y%m%d_%H%M).db"

echo "+ python3 $TOOLKIT/scripts/camera/astra_bridge.py   (log: /tmp/astra_bridge.log)"
python3 "$TOOLKIT/scripts/camera/astra_bridge.py" > /tmp/astra_bridge.log 2>&1 & pids+=($!)
echo "+ ros2 launch $TOOLKIT/scripts/rtabmap/rtabmap.launch.py database:=$DB"
ros2 launch "$TOOLKIT/scripts/rtabmap/rtabmap.launch.py" database:="$DB" & pids+=($!)
echo "Map database: $DB"
wait
