#!/bin/bash
# Why does the robot spin in place during a coordination run? (coord_dashboard/spin_diag.py)
#   ./spin_diag.sh turn                          moves the robot: short turns in place, checks signs
#   ./spin_diag.sh watch --scenario hil_cross_2  passive: start, then start the run in the dashboard
# Run inside the Jetson container with ./relay_slam.sh already running.
# Settings: the spin_diag section of coord_dashboard/coord_dashboard.yaml.
TOOLKIT="$(cd "$(dirname "$0")/.." && pwd)"
[ -f "$HOME/ros2_ws/.robotrc" ] && source "$TOOLKIT/scripts/env.sh"
CFG="$TOOLKIT/scripts/coord_dashboard/coord_dashboard.yaml"
get() { python3 -c "import yaml;c=yaml.safe_load(open('$CFG'));print(c$1)"; }
WS="$TOOLKIT/$(get "['paths']['workspace']")"
if [ -d "$TOOLKIT/../coord_core" ]; then
    export COORD_REPO="$(cd "$TOOLKIT/.." && pwd)" COORD_RESULTS="$(cd "$TOOLKIT/.." && pwd)/jetauto_recordings/coord_dashboard"
fi
REPO="${COORD_REPO:-$TOOLKIT/$(get "['paths']['repo']")}"
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
export PYTHONPATH="$REPO:$PYTHONPATH"
echo "+ python3 $TOOLKIT/scripts/coord_dashboard/spin_diag.py $*"
exec python3 "$TOOLKIT/scripts/coord_dashboard/spin_diag.py" "$@"
