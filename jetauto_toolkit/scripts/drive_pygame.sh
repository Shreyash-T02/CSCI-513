#!/bin/bash
# Drive with the pygame app (Xbox controller or keyboard). Starts the robot base
# (motors + odometry) if SLAM/navigation isn't already running it.
source "$(dirname "$0")/env.sh"
for js in /sys/class/input/js*; do [ -e "$js" ] && ensure_dev /sys/class/input "input/$(basename $js)"; done
for ev in /sys/class/input/event*; do ensure_dev /sys/class/input "input/$(basename $ev)" >/dev/null; done
ls /dev/input/js* >/dev/null 2>&1 && echo "Controller: $(ls /dev/input/js*)" || echo "No controller found: keyboard driving only (WASD/QE). Pair the Xbox pad over Bluetooth on the robot desktop to use it."
pids=()
if ! node_running odom_publisher; then
    echo "Starting robot base..."; ros2 launch controller controller.launch.py >/tmp/robot_base.log 2>&1 & pids+=($!); sleep 8
fi
trap '[ ${#pids[@]} -gt 0 ] && kill -INT ${pids[@]} 2>/dev/null; wait' INT TERM EXIT
python3 "$TOOLKIT/scripts/drive_pygame.py" "$@"
