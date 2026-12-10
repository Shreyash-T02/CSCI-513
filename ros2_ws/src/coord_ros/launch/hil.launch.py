"""Real robot as car0: hw_adapter + coord_agent on the Jetson (SCENARIO_HIL.md).

    ros2 launch coord_ros hil.launch.py scenario:=intersection_4 v_cap:=0.15

Ghost cars (car1..) run elsewhere with netem_relay / hil_bridge. Start with a low v_cap.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = {k: LaunchConfiguration(k) for k in
           ("scenario", "variant", "params_file", "v_cap", "map_x", "map_y", "map_yaw")}
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="intersection_4"),
        DeclareLaunchArgument("variant", default_value="full"),
        DeclareLaunchArgument("params_file", default_value=""),
        DeclareLaunchArgument("v_cap", default_value="0.15"),
        DeclareLaunchArgument("map_x", default_value="0.0"),
        DeclareLaunchArgument("map_y", default_value="0.0"),
        DeclareLaunchArgument("map_yaw", default_value="0.0"),
        Node(package="coord_ros", executable="hw_adapter", name="hw_adapter", output="screen",
             parameters=[{"car_id": 0, "params_file": cfg["params_file"],
                          "v_cap": cfg["v_cap"],
                          "map_x": cfg["map_x"], "map_y": cfg["map_y"],
                          "map_yaw": cfg["map_yaw"]}]),
        Node(package="coord_ros", executable="coord_agent", name="coord_agent_0", output="screen",
             parameters=[{"car_id": 0, "scenario": cfg["scenario"], "variant": cfg["variant"],
                          "params_file": cfg["params_file"]}]),
    ])
