"""Toolkit copy of the repo's hil_dry_run.launch.py with two extra arguments for the Jetson:
sim_rate_hz (sim_env step rate, repo 200) and relay_tick_s (netem_relay tick, repo 0.002).
sim_env assumes every step lasts 1/rate; on a loaded Jetson a 200 Hz timer falls behind and the
ghosts move in slow motion (seen with 4 cars). 50 Hz / 10 ms keeps up. Otherwise identical.

First real-robot run: the JetAuto as car0 against simulated ghosts, all on one machine.

On the robot (inside the Jetson's ROS 2 container, after ./relay_slam.sh is running and
the robot stands at the start of a clear, straight hallway facing along it):

    ros2 launch coord_ros hil_dry_run.launch.py                # scenario hil_cross_2

Without the robot (tests the same chain against fake_robot, e.g. in Docker):

    ros2 launch coord_ros hil_dry_run.launch.py fake:=true sim_time:=true

What runs:
- hw_adapter: TF map -> base_footprint -> /car0/odom; /car0/cmd -> /controller/cmd_vel,
  capped at v_cap, rate limited, watchdog, e-stop on /car0/estop;
- coord_agent for every car (car0 drives the robot, the others drive ghosts);
- sim_env: simulates the ghosts and checks ground truth for all cars, real one included,
  then prints SIM_DONE and ends the run;
- netem_relay: replays the measured Nov 8 Wi-Fi delays between all cars.
The robot's map frame starts where SLAM started, so map_x/y/yaw default to 0.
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
ARGS = {"scenario": "hil_cross_2", "variant": "full", "params_file": "", "v_cap": "0.25",
        "delay": f"trace:{WIFI}", "loss": "none", "seed": "0", "timeout_s": "60.0",
        "sim_rate_hz": "50.0", "relay_tick_s": "0.01", "fake": "false", "sim_time": "false", "map_x": "0.0", "map_y": "0.0", "map_yaw": "0.0"}


def nodes(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    fake, sim_time = a["fake"].lower() == "true", a["sim_time"].lower() == "true"
    ids = [c.id for c in load_scenario(a["scenario"]).cars]
    common = {"params_file": a["params_file"], "use_sim_time": sim_time}
    env = Node(package="coord_ros", executable="sim_env", name="sim_env", output="screen",
               parameters=[{"scenario": a["scenario"], "params_file": a["params_file"],
                            "timeout_s": float(a["timeout_s"]), "real_cars": [0],
                            "rate_hz": float(a["sim_rate_hz"]),
                            "publish_clock": sim_time}])
    out = [
        env,
        RegisterEventHandler(OnProcessExit(target_action=env,
                                           on_exit=[EmitEvent(event=Shutdown(reason="SIM_DONE"))])),
        Node(package="coord_ros", executable="netem_relay", name="netem_relay", output="screen",
             parameters=[{**common, "car_ids": ids, "delay": a["delay"], "loss": a["loss"],
                          "seed": int(a["seed"]), "tick_s": float(a["relay_tick_s"])}]),
        Node(package="coord_ros", executable="hw_adapter", name="hw_adapter", output="screen",
             parameters=[{**common, "car_id": 0, "v_cap": float(a["v_cap"]),
                          "map_x": float(a["map_x"]), "map_y": float(a["map_y"]),
                          "map_yaw": float(a["map_yaw"])}]),
    ]
    out += [Node(package="coord_ros", executable="coord_agent", name=f"coord_agent_{k}",
                 output="screen",
                 parameters=[{**common, "car_id": k, "scenario": a["scenario"],
                              "variant": a["variant"]}]) for k in ids]
    if fake:
        out.append(Node(package="coord_ros", executable="fake_robot", name="fake_robot",
                        output="screen", parameters=[{"use_sim_time": sim_time}]))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()]
                             + [OpaqueFunction(function=nodes)])
