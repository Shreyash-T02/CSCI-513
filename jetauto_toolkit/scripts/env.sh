#!/bin/bash
# Sourced by every script: loads ROS 2 Humble + the JetAuto workspaces.
set +u
source "$HOME/ros2_ws/.robotrc" >/dev/null 2>&1
TOOLKIT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MAPS_DIR="$HOME/ros2_ws/src/slam/maps"
export TOOLKIT MAPS_DIR

# Docker's /dev is a snapshot from container start, so devices plugged in later
# (USB drives, gamepads) exist in /sys but not /dev. Recreate the node from sysfs.
ensure_dev() {  # ensure_dev <sysfs-class-dir> <devname>
    local sys="$1/$2" dev="/dev/$2"
    [ -e "$dev" ] || [ ! -e "$sys/dev" ] && return 0
    local mm; mm=$(cat "$sys/dev")
    local type=c; [[ "$1" == *block* ]] && type=b
    sudo mkdir -p "$(dirname "$dev")"
    sudo mknod -m 666 "$dev" "$type" "${mm%%:*}" "${mm##*:}" && echo "created $dev"
}

# --no-daemon: a stale ros2 daemon can miss running nodes, which led to duplicate bases.
# --spin-time 5: the default discovery wait is too short on a busy Jetson and lists nothing.
node_running() { timeout 20 ros2 node list --no-daemon --spin-time 5 2>/dev/null | grep -q "$1"; }

# Stop a process and all its descendants with TERM. Background children of scripts ignore
# SIGINT, and `ros2 run`/`ros2 launch` don't always pass signals on, so walk the tree.
kill_tree() {  # kill_tree <pid>...
    local p c
    for p in "$@"; do
        for c in $(pgrep -P "$p"); do kill_tree "$c"; done
        kill -TERM "$p" 2>/dev/null
    done
}

# Hiwonder's ROS 1 stack on the robot's host (Melodic). After a reboot it always holds the
# motor board and sometimes the lidar too; these ask its master what is running right now.
ros1_query() {  # ros1_query node|topic <name>
    timeout 6 python3 -c "
import sys, socket, xmlrpc.client; socket.setdefaulttimeout(3)
try: _, _, s = xmlrpc.client.ServerProxy('http://127.0.0.1:11311').getSystemState('/check')
except Exception: sys.exit(1)
kind, name = sys.argv[1], sys.argv[2]
ok = name in {n for sec in s for _, ns in sec for n in ns} if kind == 'node' else bool(dict(s[0]).get(name))
sys.exit(0 if ok else 1)" "$1" "$2"
}
ros1_node() { ros1_query node "$1"; }        # ros1_node /ros_robot_controller
ros1_publishes() { ros1_query topic "$1"; }  # ros1_publishes /scan

# /dev/lidar is a udev link on the host that Docker loses on reboot. The lidar and
# the mic array are both CH340 adapters (1a86:7523); the lidar sits on port 4 of
# the robot's USB hub (path ends in .4:1.0), the mic on a sub-hub. Recreate the link if missing.
ensure_lidar() {
    [ -e /dev/lidar ] && return 0
    local t
    for t in /sys/class/tty/ttyUSB*; do
        [ -e "$t" ] || continue
        if readlink -f "$t/device" | grep -qE '\.4:1\.0/ttyUSB'; then
            sudo ln -sf "$(basename "$t")" /dev/lidar && echo "linked /dev/lidar -> $(basename "$t")"
            return 0
        fi
    done
    [ -e /dev/ttyUSB1 ] && sudo ln -sf ttyUSB1 /dev/lidar && echo "linked /dev/lidar -> ttyUSB1 (fallback)"
}
ensure_lidar

# Maps live where Hiwonder's navigation launch looks for them; a copy also goes
# to the toolkit (visible from the host desktop at ~/docker/tmp/jetauto_toolkit/maps).
TOOLKIT_MAPS="$TOOLKIT/maps"
export TOOLKIT_MAPS
