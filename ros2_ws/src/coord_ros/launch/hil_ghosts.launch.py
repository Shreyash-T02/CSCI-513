"""Laptop side of a two-machine HIL run: the ghost cars and the ground truth.

    # on the robot (Jetson container, after ./relay_slam.sh):
    ros2 launch coord_ros hil.launch.py scenario:=hil_cross_2 v_cap:=0.25
    # on the laptop (same ROS_DOMAIN_ID, both clocks on chrony):
    ros2 launch coord_ros hil_ghosts.launch.py scenario:=hil_cross_2

What runs here:
- sim_env simulates every car except the real ones (`real_cars`, default car 0). It reads
  the robot's /car0/odom over Wi-Fi so the robot counts in the ground truth, prints
  SIM_DONE and ends the run;
- one coord_agent per ghost car;
- netem_relay: messages to or from the robot pass through untouched (they already
  crossed the real Wi-Fi); ghost <-> ghost messages get the measured Wi-Fi delays.
Everything runs on wall time (no /clock), which is why both machines need chrony.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import fastsim
from fastsim.scenarios import load_scenario

WIFI = Path(fastsim.__file__).resolve().parents[1] / "config" / "traces" / "wifi_jetauto_20261108.txt"
ARGS = {"scenario": "hil_cross_2", "variant": "full", "params_file": "", "real_cars": "0",
        "delay": f"trace:{WIFI}", "loss": "none", "seed": "0", "timeout_s": "90.0"}


def nodes(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    real = [int(x) for x in a["real_cars"].split(",") if x.strip()]
    ids = [c.id for c in load_scenario(a["scenario"]).cars]
    env = Node(package="coord_ros", executable="sim_env", name="sim_env", output="screen",
               parameters=[{"scenario": a["scenario"], "params_file": a["params_file"],
                            "timeout_s": float(a["timeout_s"]), "real_cars": real,
                            "publish_clock": False}])
    out = [
        env,
        RegisterEventHandler(OnProcessExit(target_action=env,
                                           on_exit=[EmitEvent(event=Shutdown(reason="SIM_DONE"))])),
        Node(package="coord_ros", executable="netem_relay", name="netem_relay", output="screen",
             parameters=[{"car_ids": ids, "delay": a["delay"], "loss": a["loss"],
                          "seed": int(a["seed"]), "params_file": a["params_file"],
                          "real_cars": real}]),
    ]
    out += [Node(package="coord_ros", executable="coord_agent", name=f"coord_agent_{k}",
                 output="screen",
                 parameters=[{"car_id": k, "scenario": a["scenario"], "variant": a["variant"],
                              "params_file": a["params_file"]}])
            for k in ids if k not in real]
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()]
                             + [OpaqueFunction(function=nodes)])
