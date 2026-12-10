#!/bin/bash
# JetAuto Mission Control: the only command to run. It starts the dashboard (port 8092), and the
# dashboard starts the robot software itself (relay_slam.sh: motors, lidar, SLAM; see the
# services list in twin_dashboard/twin_dashboard.yaml).
#   ./twin_dashboard.sh          on the robot (Jetson container)
#   ./twin_dashboard.sh --fake   on a laptop: simulated robot, no ROS needed
#   ./twin_dashboard.sh --view ROBOT_IP   on a laptop: the robot's live tests on the MuJoCo USC campus
#        (open http://localhost:8092/?projector on the floor projector; read-only)
# Ctrl+C stops the dashboard, sends zero velocity and stops the services it started.
TOOLKIT="$(cd "$(dirname "$0")/.." && pwd)"
HERE="$TOOLKIT/scripts/twin_dashboard"
FAKE=0; for a in "$@"; do [ "$a" = "--fake" ] || [ "$a" = "--view" ] && FAKE=1; done   # --view: no ROS either

if [ $FAKE = 0 ]; then
    # robot: env.sh loads ROS 2 Humble + the JetAuto workspaces (and fixes /dev/lidar)
    if [ -f "$HOME/ros2_ws/.robotrc" ]; then
        echo "+ source $TOOLKIT/scripts/env.sh"; source "$TOOLKIT/scripts/env.sh"
    elif [ -z "$ROS_DISTRO" ] && [ -f /opt/ros/humble/setup.bash ]; then
        echo "+ source /opt/ros/humble/setup.bash"; source /opt/ros/humble/setup.bash
    fi
    if [ -z "$ROS_DISTRO" ]; then
        echo "No ROS 2 here. On a laptop without the robot run: $0 --fake"; exit 1
    fi
    # CSCI-513 messages (coord_msgs), if the coord dashboard has built them
    for ws in "$TOOLKIT/coord_ws/install/setup.bash"; do
        [ -f "$ws" ] && { echo "+ source $ws"; source "$ws"; }
    done
fi

PY=python3
# twin (MuJoCo + campus) only where wanted: not on the robot (twin.physics_on_robot, saves RAM)
TWIN=True
if python3 -c "import yaml" 2>/dev/null; then
    get() { python3 -c "import yaml;c=yaml.safe_load(open('$HERE/twin_dashboard.yaml'));print(c$1)"; }
    TWIN=$(get "['twin']['physics']")
    [ -f "$HOME/ros2_ws/.robotrc" ] && TWIN=$(get "['twin'].get('physics_on_robot', False)")
fi
# install only what is missing; numpy is pinned below 2 only where ROS 2 Humble needs it
MISSING=()
PKGS="numpy:numpy yaml:pyyaml tornado:tornado"
[ "$TWIN" = "True" ] && PKGS="$PKGS mujoco:mujoco"
for pair in $PKGS; do
    python3 -c "import ${pair%%:*}" 2>/dev/null || MISSING+=("${pair#*:}")
done
if [ ${#MISSING[@]} -gt 0 ]; then
    [ -n "$ROS_DISTRO" ] && MISSING=("${MISSING[@]/#numpy/numpy<2}") && MISSING+=("numpy<2")
    echo "+ python3 -m pip install --user ${MISSING[*]}"
    python3 -m pip install --user "${MISSING[@]}" || \
        echo "Some packages could not be installed: without mujoco the page runs without the twin."
fi
if [ "$TWIN" = "True" ] && [ ! -f "$TOOLKIT/twin_assets/map_scaled/usc_drive_1to10.xml" ]; then
    echo "+ $HERE/fetch_twin_assets.sh"
    "$HERE/fetch_twin_assets.sh" || echo "Twin assets not fetched: the page runs without the campus."
fi

PORT=$(python3 -c "import yaml;print(yaml.safe_load(open('$HERE/twin_dashboard.yaml'))['server']['port'])")
for ip in $(hostname -I 2>/dev/null); do case $ip in 172.17.*|*:*) ;; *) echo "Open:  http://$ip:$PORT";; esac; done
echo "Open:  http://localhost:$PORT   (on this machine)"
echo "+ $PY $HERE/server.py $*"
exec $PY "$HERE/server.py" "$@"
