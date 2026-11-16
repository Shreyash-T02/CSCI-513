# ROS 2 Humble with the extra Python the coord stack needs. Build and test with:
#   docker build -t coord-ros ros2_ws/docker
#   docker run --rm -v "$PWD":/repo -v <bag dir>:/bag:ro coord-ros /repo/ros2_ws/tools/ros_test.sh
FROM ros:humble-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir "numpy>=1.25,<2" pyyaml
