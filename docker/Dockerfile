# ROS 2 tutorial image: ROS 2 desktop tools, Gazebo, Nav2 and the tutorial examples.
#
# Build it from the root of this repository:
#   docker build -f docker/Dockerfile -t ros2-tutorial .
#
# Works on x86_64 (amd64) and ARM64 (Apple Silicon, Raspberry Pi 5, Jetson).
ARG ROS_DISTRO=lyrical
FROM ros:${ROS_DISTRO}-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8

# ROS 2 packages used in the lessons, plus a few tools for GUI apps.
# The ros:<distro> base image already has the ROS apt source set up.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-desktop \
      ros-${ROS_DISTRO}-ros-gz \
      ros-${ROS_DISTRO}-navigation2 \
      ros-${ROS_DISTRO}-nav2-bringup \
      ros-${ROS_DISTRO}-nav2-minimal-tb3-sim \
      ros-${ROS_DISTRO}-nav2-minimal-tb4-sim \
      ros-${ROS_DISTRO}-joint-state-publisher-gui \
      ros-${ROS_DISTRO}-xacro \
      ros-${ROS_DISTRO}-rqt-tf-tree \
      ros-${ROS_DISTRO}-teleop-twist-keyboard \
      ros-${ROS_DISTRO}-rosbag2-storage-mcap \
      ros-dev-tools \
      mesa-utils libgl1-mesa-dri x11-apps xvfb \
      sudo nano less iputils-ping \
    && rm -rf /var/lib/apt/lists/*

# Ubuntu 26.04 images come with a user called "ubuntu" (uid 1000).
# Rename it to "ros" so files you create in mounted folders belong to you.
RUN usermod -l ros -d /home/ros -m ubuntu \
    && groupmod -n ros ubuntu \
    && usermod -aG video ros \
    && echo "ros ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ros \
    && chmod 0440 /etc/sudoers.d/ros

USER ros
WORKDIR /home/ros
SHELL ["/bin/bash", "-c"]

# Build the tutorial example packages into ~/ros2_ws.
COPY --chown=ros:ros examples /home/ros/ros2_ws/src
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && cd /home/ros/ros2_ws \
    && colcon build --symlink-install \
    && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /home/ros/.bashrc \
    && echo "source /home/ros/ros2_ws/install/setup.bash" >> /home/ros/.bashrc

COPY --chown=ros:ros scripts /home/ros/scripts

CMD ["bash"]
