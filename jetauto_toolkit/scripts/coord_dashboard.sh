#!/bin/bash
# CSCI-513 coordination dashboard: CBF + lease-lock scheduler tests, the 4 scenarios with
# ghost cars, fake-robot ROS runs and real-robot runs, all from the browser.
#   ./coord_dashboard.sh          then open the printed address (port 8091) and press "Run all tests"
# Works on the robot and on a desktop. Without ROS 2 Humble only the offline tests run.
# Settings: coord_dashboard/coord_dashboard.yaml. Results: CSCI-513/jetauto_recordings/coord_dashboard/
# Ctrl+C stops the dashboard and every test it started.
TOOLKIT="$(cd "$(dirname "$0")/.." && pwd)"
# robot only: env.sh loads the JetAuto workspaces (and fixes /dev/lidar, which a desktop must not do)
[ -f "$HOME/ros2_ws/.robotrc" ] && source "$TOOLKIT/scripts/env.sh"
if [ -z "$ROS_DISTRO" ] && [ -f /opt/ros/humble/setup.bash ]; then
    echo "+ source /opt/ros/humble/setup.bash"; source /opt/ros/humble/setup.bash
fi
CFG="$TOOLKIT/scripts/coord_dashboard/coord_dashboard.yaml"
get() { python3 -c "import yaml,sys;c=yaml.safe_load(open('$CFG'));print(c$1)"; }
REPO="$TOOLKIT/$(get "['paths']['repo']")"
WS="$TOOLKIT/$(get "['paths']['workspace']")"
BRANCH="$(get "['paths']['repo_branch']")"
PORT=$(get "['server']['port']")

if [ -d "$TOOLKIT/../coord_core" ]; then
    # the toolkit sits inside a CSCI-513 checkout (branch nirmal/coord-dashboard): test that checkout
    export COORD_REPO="$(cd "$TOOLKIT/.." && pwd)" COORD_RESULTS="$(cd "$TOOLKIT/.." && pwd)/jetauto_recordings/coord_dashboard"
    REPO="$COORD_REPO"
    echo "Testing the CSCI-513 checkout around the toolkit: $REPO"
elif [ ! -d "$TOOLKIT/CSCI-513/.git" ]; then
    echo "+ git clone https://github.com/Shreyash-T02/CSCI-513.git $TOOLKIT/CSCI-513"
    git clone https://github.com/Shreyash-T02/CSCI-513.git "$TOOLKIT/CSCI-513" || exit 1
fi
if [ -z "$COORD_REPO" ] && [ ! -d "$REPO" ]; then
    echo "+ git -C $TOOLKIT/CSCI-513 fetch --all --prune"
    git -C "$TOOLKIT/CSCI-513" fetch --all --prune
    echo "+ git -C $TOOLKIT/CSCI-513 worktree add $REPO -b hil-latest $BRANCH"
    git -C "$TOOLKIT/CSCI-513" worktree add "$REPO" -b hil-latest "$BRANCH" || exit 1
fi
if [ ! -f "$WS/install/setup.bash" ]; then
    if command -v colcon >/dev/null && [ -n "$ROS_DISTRO" ]; then
        echo "+ colcon --log-base $WS/log build --base-paths $REPO/ros2_ws/src --build-base $WS/build --install-base $WS/install   (first time, ~2 min)"
        colcon --log-base "$WS/log" build --base-paths "$REPO/ros2_ws/src" --build-base "$WS/build" --install-base "$WS/install" || exit 1
    else
        echo "No ROS 2 Humble + colcon here: offline CBF/scheduler tests and unit tests only."
    fi
fi
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
export PYTHONPATH="$REPO:$PYTHONPATH"
python3 -c "import tornado, yaml, numpy, pandas" 2>/dev/null || {
    echo "+ python3 -m pip install --user tornado pyyaml numpy pandas matplotlib pytest"
    python3 -m pip install --user tornado pyyaml numpy pandas matplotlib pytest || exit 1; }

for ip in $(hostname -I 2>/dev/null); do case $ip in 172.17.*|*:*) ;; *) echo "Open:  http://$ip:$PORT";; esac; done
echo "Open:  http://localhost:$PORT   (on this machine)"
echo "+ python3 $TOOLKIT/scripts/coord_dashboard/server.py"
exec python3 "$TOOLKIT/scripts/coord_dashboard/server.py"
