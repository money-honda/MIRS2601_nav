# Jetson 用 ROS 2 Jazzy: LiDAR・点群フィルター・SLAM・地図配信だけを動かす(走行系は Pi 5)。
FROM ros:jazzy-ros-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-rmw-fastrtps-cpp \
        ros-jazzy-tf2-ros python3-numpy git build-essential cmake \
    && rm -rf /var/lib/apt/lists/*
# Pi 5 と同じリビジョン(PROGRAMS.md)
RUN mkdir -p /opt/sllidar/src && cd /opt/sllidar/src \
    && git clone https://github.com/Slamtec/sllidar_ros2.git && git -C sllidar_ros2 checkout 3430009 \
    && cd .. && . /opt/ros/jazzy/setup.sh && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
