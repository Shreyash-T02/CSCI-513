#!/bin/bash
# Wrapper so VS Code tasks get the ROS environment. Usage: waypoints.sh teach|run|list [name] [--loop]
source "$(dirname "$0")/env.sh"
# teach mode needs /joy for the A/B buttons
if [ "$1" = teach ] && ! node_running joy_node; then ros2 run joy joy_node & trap 'kill -INT $!' EXIT; fi
python3 "$TOOLKIT/scripts/waypoints.py" "$@"
