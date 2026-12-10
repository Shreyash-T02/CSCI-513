#!/bin/bash
# SLAM on top of Hiwonder's ROS 1 stack, for after a reboot, when that stack holds the motor
# board. Gives the full TF chain map -> odom -> base_footprint in ROS 2, which is what the
# CSCI-513 hw_adapter looks up:
#   - camera/ros1_relay.py: Hiwonder's IMU, battery and TF (odom -> base_footprint from its
#     EKF, plus the robot's fixed frames) into ROS 2, our drive commands back out, and its
#     lidar when its driver runs (otherwise our lidar driver is started here)
#   - slam_toolbox with Hiwonder's settings (slam/config/slam.yaml): map and map -> odom
# Drive with ./dashboard.sh or the Xbox controller. Ctrl+C stops everything.
# Settings (lidar watchdog): relay_slam.yaml next to this script.
source "$(dirname "$0")/env.sh"
CFG="$(dirname "$0")/relay_slam.yaml"
get() { python3 -c "import yaml;c=yaml.safe_load(open('$CFG'));print(c$1)"; }
# one node listing for both checks (each `ros2 node list` takes seconds on a busy Jetson)
NODES="$(timeout 20 ros2 node list --no-daemon --spin-time 3 2>/dev/null)"
if grep -qE "odom_publisher|slam_toolbox" <<<"$NODES"; then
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
    start_lidar() {
        echo "+ ros2 launch peripherals lidar.launch.py   (log: /tmp/relay_lidar.log)"
        ros2 launch peripherals lidar.launch.py >> /tmp/relay_lidar.log 2>&1 & LIDAR_PID=$!; pids+=($LIDAR_PID)
    }
    lidar_usb_device() {  # the USB device (e.g. .../1-2.2.4) that /dev/lidar belongs to
        local d
        d="$(readlink -f "/sys/class/tty/$(basename "$(readlink -f /dev/lidar)")/device" 2>/dev/null)"
        while [ -n "$d" ] && [ "$d" != "/" ] && ! [[ "$(basename "$d")" =~ ^[0-9]+-[0-9.]+$ ]]; do d="$(dirname "$d")"; done
        [ -f "$d/authorized" ] && echo "$d"
    }
    usb_replug_lidar() {  # USB port of the lidar off and on again, like pulling the plug
        [ -n "$LIDAR_USB" ] || { echo "Lidar: no USB device found for /dev/lidar"; return 1; }
        echo "+ echo 0 | sudo tee $LIDAR_USB/authorized; sleep $(get "['lidar_usb_off_s']"); echo 1 | sudo tee $LIDAR_USB/authorized"
        echo 0 | sudo -n tee "$LIDAR_USB/authorized" >/dev/null && sleep "$(get "['lidar_usb_off_s']")" && \
            echo 1 | sudo -n tee "$LIDAR_USB/authorized" >/dev/null || return 1
        local k                                         # wait for its serial port to come back
        for k in $(seq 1 20); do ls "$LIDAR_USB"/*/ttyUSB* >/dev/null 2>&1 && break; sleep 0.5; done
        sleep "$(get "['lidar_settle_s']")"
        sudo -n rm -f /dev/lidar; ensure_lidar          # it usually comes back as another ttyUSB
    }
    LIDAR_USB="$(lidar_usb_device)"
    : > /tmp/relay_lidar.log
    start_lidar
    if [ "$(get "['lidar_watchdog']")" = "True" ]; then
        TOPIC="$(get "['lidar_topic']")"; WAIT="$(get "['lidar_first_scan_s']")"
        for try in $(seq 0 "$(get "['lidar_retries']")"); do
            echo "+ python3 lidar_first_scan.py $TOPIC $WAIT   (lidar watchdog)"
            if timeout $((WAIT + 60)) python3 "$TOOLKIT/scripts/lidar_first_scan.py" "$TOPIC" "$WAIT"; then
                echo "Lidar: scans arriving on $TOPIC"; break
            fi
            if [ "$try" -ge "$(get "['lidar_retries']")" ]; then
                echo "Lidar: NO SCANS after $try software replug(s). Check that the lidar top is spinning; if not,"
                echo "       unplug and replug the lidar USB (and the small cable on its adapter board), then restart."
                break
            fi
            echo "Lidar: connected but no scan in $WAIT s (known RPLIDAR hang): restarting it with a USB replug"
            kill_tree "$LIDAR_PID"; wait "$LIDAR_PID" 2>/dev/null
            usb_replug_lidar && start_lidar
        done
    fi
fi
sleep "$(get "['slam_start_delay_s']")"
SLAM_PARAMS="$(ros2 pkg prefix slam)/share/slam/config/slam.yaml"
[ -f "$SLAM_PARAMS" ] || SLAM_PARAMS="$HOME/ros2_ws/src/slam/config/slam.yaml"
echo "+ ros2 run slam_toolbox sync_slam_toolbox_node --ros-args --params-file $SLAM_PARAMS -r scan:=/scan"
ros2 run slam_toolbox sync_slam_toolbox_node --ros-args --params-file "$SLAM_PARAMS" -r scan:=/scan -r __node:=slam_toolbox & pids+=($!)
echo "TF map -> base_footprint will be available once the first scan is matched (a few seconds)."
if [ -n "$LIDAR_PID" ] && [ "$(get "['lidar_replug_watch']")" = "True" ]; then
    # Keep watching the lidar's USB port: when it is unplugged and plugged back in (it comes back
    # as another ttyUSB), restart the lidar driver on the new port; SLAM carries on with the scans.
    # Nov 29: the lidar stopped mid-session, was replugged, and the old driver never saw it again.
    LIDAR_TTY="$(readlink -f /dev/lidar)"
    PERIOD="$(get "['lidar_watch_period_s']")"; SETTLE="$(get "['lidar_settle_s']")"
    echo "Lidar: watching $LIDAR_TTY (replug it any time; the driver restarts by itself)"
    while true; do
        sleep "$PERIOD"
        [ -e "$LIDAR_TTY" ] && continue
        echo "Lidar: $LIDAR_TTY is gone (unplugged); waiting for it to come back"
        kill_tree "$LIDAR_PID"; wait "$LIDAR_PID" 2>/dev/null
        until [ -e /dev/lidar ]; do sleep 1; ensure_lidar >/dev/null 2>&1; done
        sleep "$SETTLE"
        LIDAR_TTY="$(readlink -f /dev/lidar)"
        echo "Lidar: back on $LIDAR_TTY, restarting the driver"
        start_lidar
    done
fi
wait
