FROM ros:jazzy-ros-base@sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c AS tooling

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential python3-colcon-common-extensions python3-pytest python3-yaml \
    ros-jazzy-ament-cmake-gtest ros-jazzy-ament-cmake-pytest ros-jazzy-rosbag2 \
    && rm -rf /var/lib/apt/lists/*

FROM tooling AS workspace
WORKDIR /ros2_ws
COPY ros2_ws/src/ src/
RUN . /opt/ros/jazzy/setup.sh && colcon build --symlink-install --executor sequential
COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
