#!/usr/bin/env bash
# Build ros2_ws and run the ROS 2 integration checks (inside the coord-ros container).
#   1. sim: N coord_agent processes over netem_relay in sim_env, checked on ground truth
#   2. hw:  hw_adapter fed by a real robot bag (if /bag is mounted), checked by hw_probe
set -eo pipefail
REPO=${REPO:-/repo}
export PYTHONPATH="$REPO:${PYTHONPATH:-}"
source /opt/ros/humble/setup.bash
# The sim run uses sim_env's /clock, so it does not need a stable wall clock, but report
# it: a stepping wall clock is what a real robot must never have (chrony must slew).
python3 - <<'PY' || true
import sys, time
w0, m0 = time.time(), time.monotonic()
worst = 0.0
for _ in range(30):
    time.sleep(0.1)
    worst = max(worst, abs((time.time() - w0) - (time.monotonic() - m0)))
if worst > 0.02:
    sys.exit(f"== WARNING: wall clock stepped by {worst*1e3:.0f} ms in 3 s (sim uses /clock, so it still runs)")
print(f"== clock ok (wall vs monotonic drift {worst*1e3:.1f} ms in 3 s)")
PY
colcon --log-base /tmp/log build --base-paths "$REPO/ros2_ws/src" \
    --build-base /tmp/build --install-base /tmp/install --event-handlers console_cohesion- >/tmp/build.log 2>&1 \
    || { tail -50 /tmp/build.log; exit 1; }
source /tmp/install/setup.bash
echo "== build ok"

SCEN=${SCEN:-intersection_4}
timeout 180 ros2 launch coord_ros sim.launch.py scenario:="$SCEN" \
    delay:="${DELAY:-lognormal:0.05,0.15}" loss:="${LOSS:-ge:0.01,0.3}" seed:=1 >/tmp/sim.log 2>&1 || true
grep -E "relaying|sent=" /tmp/sim.log | tail -2
python3 - <<'PY'
import json, re, sys
line = next((l for l in open("/tmp/sim.log") if "SIM_DONE" in l), None)
if line is None:
    print(open("/tmp/sim.log").read()[-3000:]); sys.exit("no SIM_DONE")
s = json.loads(line.split("SIM_DONE ", 1)[1])
print("== sim", s)
ok = s["all_finished"] and not s["collision"] and max(s["max_cars_inside_region"].values()) <= 1
sys.exit(0 if ok else "sim check FAILED")
PY

if [ -d /bag ]; then
  ros2 run coord_ros hw_adapter --ros-args -p rate_hz:=20.0 >/tmp/hw.log 2>&1 &
  HW=$!
  python3 "$REPO/ros2_ws/tools/hw_probe.py" >/tmp/probe.log 2>&1 &
  PROBE=$!
  sleep 2
  T0=$SECONDS
  ros2 bag play /bag --topics /tf /tf_static >/tmp/play.log 2>&1
  echo "== bag played in $((SECONDS - T0)) s"
  wait $PROBE || { cat /tmp/probe.log /tmp/hw.log; exit 1; }
  kill $HW 2>/dev/null || true
  cat /tmp/probe.log
fi
# 3. HIL dry run: hw_adapter + agents + ghosts, with fake_robot standing in for the JetAuto.
#    Both cars request at startup; whichever request is heard first goes first and the
#    other must wait at its line. Either order is correct, so only safety, liveness and
#    one-at-a-time are required; the order is printed.
timeout 120 ros2 launch coord_ros hil_dry_run.launch.py fake:=true sim_time:=true >/tmp/hil.log 2>&1 || true
python3 - <<'PY'
import json, sys
line = next((l for l in open("/tmp/hil.log") if "SIM_DONE" in l), None)
if line is None:
    print(open("/tmp/hil.log").read()[-3000:]); sys.exit("hil: no SIM_DONE")
s = json.loads(line.split("SIM_DONE ", 1)[1])
print("== hil dry run", s)
f = s["finish_s"]
print("== first through the box:", "ghost (robot waited)" if f["1"] < f["0"] else "robot (ghost waited)")
ok = s["all_finished"] and not s["collision"] and max(s["max_cars_inside_region"].values()) <= 1
sys.exit(0 if ok else "hil dry run check FAILED")
PY

echo "== all ROS checks passed"
