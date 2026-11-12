#!/usr/bin/env bash
# Host-side: rehearse the two-machine HIL run with two containers on one Docker network.
# Usage (repo root, Docker running, image built from ros2_ws/docker): bash ros2_ws/tools/hil_two_machine_test.sh
set -eo pipefail
REPO=$(pwd -W 2>/dev/null || pwd)
NET=coord-hil
docker network create $NET >/dev/null 2>&1 || true
docker rm -f coord-robot coord-laptop >/dev/null 2>&1 || true
trap 'docker rm -f coord-robot coord-laptop >/dev/null 2>&1 || true' EXIT
# Same order as on hardware: laptop (ghosts, ground truth) first, then the robot.
MSYS_NO_PATHCONV=1 docker run -d --name coord-laptop --network $NET -v "$REPO:/repo"     coord-ros bash /repo/ros2_ws/tools/hil_two_machine.sh laptop >/dev/null
sleep 25                                           # laptop side builds and starts
MSYS_NO_PATHCONV=1 docker run -d --name coord-robot --network $NET -v "$REPO:/repo"     coord-ros bash /repo/ros2_ws/tools/hil_two_machine.sh robot >/dev/null
code=$(docker wait coord-laptop)
docker logs coord-laptop 2>&1 | tail -6
exit "$code"
