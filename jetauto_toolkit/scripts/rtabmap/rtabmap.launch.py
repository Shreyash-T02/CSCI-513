"""Robot Shazam RTAB-Map: motors + odometry + IMU, lidar, and RTAB-Map (settings: rtabmap.yaml).

The camera comes from camera/astra_bridge.py, started separately by rtabmap_start.sh.
Unlike Hiwonder's rtabmap_slam.launch.py this does not start their ROS 2 camera driver
(the camera belongs to the ROS 1 container, so that driver only retries and burns CPU).
    ros2 launch rtabmap.launch.py database:=/path/map.db
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    cfg = yaml.safe_load(open(os.path.join(HERE, 'rtabmap.yaml')))
    params = dict(cfg['rtabmap']['ros__parameters'])
    t = cfg['topics']
    controller = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('controller'), 'launch', 'controller.launch.py')))
    lidar = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('peripherals'), 'launch', 'lidar.launch.py')),
        launch_arguments={'scan_topic': t['scan'], 'scan_raw': '/scan_raw', 'lidar_frame': 'lidar_frame'}.items())
    rtabmap = Node(
        package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
        parameters=[params, {'database_path': LaunchConfiguration('database')}],
        remappings=[('rgb/image', t['rgb']), ('rgb/camera_info', t['rgb_info']),
                    ('depth/image', t['depth']), ('scan', t['scan']), ('odom', t['odom'])])
    return LaunchDescription([
        DeclareLaunchArgument('database', default_value=os.path.expanduser('~/.ros/rtabmap.db')),
        controller,
        lidar,
        TimerAction(period=10.0, actions=[rtabmap]),   # let odometry and TF come up first
    ])
