FROM ros:jazzy-ros-base-noble

ENV DEBIAN_FRONTEND=noninteractive

# Use signed mirrors that are fast from the current network. Package signatures
# are still checked with the Ubuntu and Open Robotics keys shipped in the image.
ARG UBUNTU_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ubuntu
ARG ROS2_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu
RUN sed -i \
        -e "s|http://archive.ubuntu.com/ubuntu/|${UBUNTU_MIRROR}/|g" \
        -e "s|http://security.ubuntu.com/ubuntu/|${UBUNTU_MIRROR}/|g" \
        /etc/apt/sources.list.d/ubuntu.sources \
    && sed -i \
        -e "s|http://packages.ros.org/ros2/ubuntu|${ROS2_MIRROR}|g" \
        -e "s|^Types: deb deb-src$|Types: deb|g" \
        /etc/apt/sources.list.d/ros2.sources

# ROS 2 Jazzy + MoveIt 2 + Gazebo Harmonic. Gazebo is installed through
# Jazzy's vendor packages so that the ROS / Gazebo versions stay compatible.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-jazzy-desktop \
        ros-jazzy-moveit \
        ros-jazzy-moveit-setup-assistant \
        ros-jazzy-ros-gz \
        ros-jazzy-gz-ros2-control \
        ros-jazzy-ros2-control \
        ros-jazzy-ros2-controllers \
        ros-jazzy-xacro \
        ros-jazzy-joint-state-publisher-gui \
        python3-colcon-common-extensions \
        python3-rosdep \
        python3-vcstool \
        python3-numpy \
        python3-sympy \
        python3-matplotlib \
        git \
        mesa-utils \
    && rm -rf /var/lib/apt/lists/*
    # Kinematics and dynamics dependency required by the Franka stack.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ros-jazzy-pinocchio \
    && rm -rf /var/lib/apt/lists/*

ENV ROS_DISTRO=jazzy
ENV QT_X11_NO_MITSHM=1

WORKDIR /workspace

CMD ["bash"]
