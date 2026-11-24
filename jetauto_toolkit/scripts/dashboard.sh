#!/bin/bash
# Robot Shazam dashboard in the browser: 3D robot, lidar, map, depth camera with a live
# point cloud, RTAB-Map 3D map, IMU, battery, wheels, project (car0) topics, topic health,
# drive pad and E-STOP. Settings: dashboard/dashboard.yaml.
#   ./dashboard.sh          dashboard only (shows whatever is already running)
#   ./dashboard.sh rtabmap  also start 3D mapping: motors + lidar + depth camera + RTAB-Map
#   ./dashboard.sh slam     also start 2D SLAM (slam_toolbox, no camera)
#   ./dashboard.sh base     also start just the motors + odometry + IMU
# Then open the printed address on a laptop or phone on the same Wi-Fi. Ctrl+C stops it all.
source "$(dirname "$0")/env.sh"
pids=()
stop_children() { kill_tree "${pids[@]}"; wait; }
trap stop_children EXIT
trap 'exit 130' INT TERM
run_bg() { echo "+ $*  (log: $LOG)"; "$@" > "$LOG" 2>&1 & pids+=($!); }

case "$1" in
    rtabmap)
        if node_running odom_publisher; then echo "Robot software already running; run ./stop_all.sh first for RTAB-Map."; exit 1
        else LOG=/tmp/dashboard_rtabmap.log run_bg "$TOOLKIT/scripts/rtabmap_start.sh"; fi ;;
    slam)
        if node_running odom_publisher; then echo "Robot software already running; not starting SLAM again."
        else LOG=/tmp/dashboard_slam.log run_bg env NO_RVIZ=1 "$TOOLKIT/scripts/slam_start.sh"; fi ;;
    base)
        if node_running odom_publisher; then echo "Robot base already running."
        else LOG=/tmp/dashboard_base.log run_bg ros2 launch controller controller.launch.py; fi ;;
    "") node_running odom_publisher || echo "Note: the robot base isn't running, so driving won't work. Use: ./dashboard.sh base   (or slam)" ;;
    *) echo "usage: $0 [rtabmap|slam|base]"; exit 1 ;;
esac

port=$(python3 -c "import yaml;print(yaml.safe_load(open('$TOOLKIT/scripts/dashboard/dashboard.yaml'))['server']['port'])")
for ip in $(hostname -I); do case $ip in 172.17.*|*:*) ;; *) echo "Open:  http://$ip:$port";; esac; done
echo "+ python3 $TOOLKIT/scripts/dashboard/server.py"
python3 "$TOOLKIT/scripts/dashboard/server.py"
