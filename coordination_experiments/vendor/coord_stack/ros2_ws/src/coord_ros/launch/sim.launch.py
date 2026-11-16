"""N decentralized cars in sim_env: one coord_agent process per car + netem_relay.

    ros2 launch coord_ros sim.launch.py scenario:=intersection_4 variant:=full \
        delay:=lognormal:0.04,0.12 loss:=ge:0.02,0.3 seed:=3

sim_env publishes /clock and every other node runs on it (use_sim_time), so the run does
not depend on the host's wall clock. Shuts everything down when sim_env reports SIM_DONE.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from fastsim.scenarios import load_scenario

ARGS = {"scenario": "intersection_4", "variant": "full", "delay": "const:0", "loss": "none",
        "seed": "0", "params_file": "", "timeout_s": "90.0", "cbf_backend": ""}


def nodes(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    ids = [c.id for c in load_scenario(a["scenario"]).cars]
    env = Node(package="coord_ros", executable="sim_env", name="sim_env", output="screen",
               parameters=[{"scenario": a["scenario"], "params_file": a["params_file"],
                            "timeout_s": float(a["timeout_s"])}])
    out = [env,
           Node(package="coord_ros", executable="netem_relay", name="netem_relay", output="screen",
                parameters=[{"car_ids": ids, "delay": a["delay"], "loss": a["loss"],
                             "seed": int(a["seed"]), "params_file": a["params_file"],
                             "use_sim_time": True}]),
           RegisterEventHandler(OnProcessExit(target_action=env,
                                              on_exit=[EmitEvent(event=Shutdown(reason="SIM_DONE"))]))]
    out += [Node(package="coord_ros", executable="coord_agent", name=f"coord_agent_{k}",
                 output="screen",
                 parameters=[{"car_id": k, "scenario": a["scenario"], "variant": a["variant"],
                              "params_file": a["params_file"], "cbf_backend": a["cbf_backend"],
                              "use_sim_time": True}])
            for k in ids]
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()]
                             + [OpaqueFunction(function=nodes)])
