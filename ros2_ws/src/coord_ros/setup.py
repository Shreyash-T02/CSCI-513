from glob import glob

from setuptools import find_packages, setup

setup(
    name="coord_ros",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/coord_ros"]),
        ("share/coord_ros", ["package.xml"]),
        ("share/coord_ros/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Shaili Gandhi",
    description="ROS 2 nodes around coord_core",
    license="MIT",
    entry_points={"console_scripts": [
        "coord_agent = coord_ros.agent_node:main",
        "netem_relay = coord_ros.relay_node:main",
        "sim_env = coord_ros.sim_env_node:main",
        "hw_adapter = coord_ros.hw_adapter_node:main",
        "fake_robot = coord_ros.fake_robot_node:main",
    ]},
)
