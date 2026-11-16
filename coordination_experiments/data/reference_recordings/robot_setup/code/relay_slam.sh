#!/bin/bash
# SLAM on top of Hiwonder's ROS 1 stack, for after a reboot, when that stack holds the motor
# board. Gives the full TF chain map -> odom -> base_footprint in ROS 2, which is what the
# CSCI-513 hw_adapter looks up:
#   - camera/ros1_relay.py: Hiwonder's IMU, battery and TF (odom -> base_footprint from its
#     EKF, plus the robot's fixed frames) into ROS 2, our drive commands back out, and its
#     lidar when its driver runs (otherwise our lidar driver is started here)
#   - slam_toolbox with Hiwonder's settings (slam/config/slam.yaml): map and map -> odom
# Drive with ./dashboard.sh or the Xbox controller. Ctrl+C stops everything.
source "$(dirname "$0")/env.sh"
if node_running odom_publisher || node_running slam_toolbox; then
    echo "Robot software is already running. Run ./stop_all.sh first."
    exit 1
fi
pids=()
stop_children() { kill_tree "${pids[@]}"; wait; }
trap stop_children EXIT
trap 'exit 130' INT TERM

echo "+ python3 $TOOLKIT/scripts/camera/ros1_relay.py   (log: /tmp/ros1_relay.log)"
python3 "$TOOLKIT/scripts/camera/ros1_relay.py" > /tmp/ros1_relay.log 2>&1 & pids+=($!)
if ros1_publishes /scan; then
    echo "Lidar: Hiwonder's ROS 1 driver (relayed)"
else
    echo "Lidar: Hiwonder's stack isn't using it, so starting ours"
    echo "+ ros2 launch peripherals lidar.launch.py   (log: /tmp/relay_lidar.log)"
    ros2 launch peripherals lidar.launch.py > /tmp/relay_lidar.log 2>&1 & pids+=($!)
fi
sleep 5
SLAM_PARAMS="$(ros2 pkg prefix slam)/share/slam/config/slam.yaml"
[ -f "$SLAM_PARAMS" ] || SLAM_PARAMS="$HOME/ros2_ws/src/slam/config/slam.yaml"
echo "+ ros2 run slam_toolbox sync_slam_toolbox_node --ros-args --params-file $SLAM_PARAMS -r scan:=/scan"
ros2 run slam_toolbox sync_slam_toolbox_node --ros-args --params-file "$SLAM_PARAMS" -r scan:=/scan -r __node:=slam_toolbox & pids+=($!)
echo "TF map -> base_footprint will be available once the first scan is matched (a few seconds)."
wait
