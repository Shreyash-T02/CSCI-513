#!/usr/bin/env bash
# Two-machine HIL rehearsal, run inside the coord-ros container (see hil_two_machine_test.sh).
#   robot:  fake_robot (stands in for the JetAuto) + hil.launch.py (hw_adapter + car0 agent)
#   laptop: hil_ghosts.launch.py (ghosts, relay, ground truth); checks SIM_DONE and exits
set -eo pipefail
ROLE=$1
REPO=${REPO:-/repo}
export PYTHONPATH="$REPO:${PYTHONPATH:-}"
source /opt/ros/humble/setup.bash
colcon --log-base /tmp/log build --base-paths "$REPO/ros2_ws/src" --build-base /tmp/build \
    --install-base /tmp/install >/tmp/build.log 2>&1 || { tail -30 /tmp/build.log; exit 1; }
source /tmp/install/setup.bash
SCEN=${SCEN:-hil_cross_2}
if [ "$ROLE" = robot ]; then
  ros2 run coord_ros fake_robot &
  exec ros2 launch coord_ros hil.launch.py scenario:="$SCEN" v_cap:=0.25
fi
timeout 150 ros2 launch coord_ros hil_ghosts.launch.py scenario:="$SCEN" >/tmp/ghosts.log 2>&1 || true
grep -E "relaying" /tmp/ghosts.log | head -1
python3 - <<'PY'
import json, sys
line = next((l for l in open("/tmp/ghosts.log") if "SIM_DONE" in l), None)
if line is None:
    print(open("/tmp/ghosts.log").read()[-3000:]); sys.exit("no SIM_DONE")
s = json.loads(line.split("SIM_DONE ", 1)[1])
print("== two-machine HIL", s)
f = s["finish_s"]
if s["all_finished"]:
    print("== first through the box:", "ghost (robot waited)" if f["1"] < f["0"] else "robot (ghost waited)")
moved = s.get("all_finished") and f["0"] > 3.0      # the robot really drove during the run
ok = moved and not s["collision"] and max(s["max_cars_inside_region"].values()) <= 1
sys.exit(0 if ok else "two-machine HIL check FAILED")
PY
echo "== two-machine HIL passed"
