# ROS 2 Jazzy + Gazebo Harmonic image for 03_code (proposal Table I).
# Runs headless (batch runs / video recording) and with GUI (X11 + /dev/dri).

FROM osrf/ros:jazzy-desktop

ARG DEBIAN_FRONTEND=noninteractive

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
    ffmpeg \
    libegl1 \
    libgl1-mesa-dri \
    libglu1-mesa \
    libglx-mesa0 \
    mesa-utils \
    python3-colcon-common-extensions \
    python3-matplotlib \
    python3-numpy \
    python3-opencv \
    python3-pytest \
    python3-scipy \
    ros-jazzy-ros-gz \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-ros-gz-interfaces \
    ros-jazzy-ros-gz-sim \
    x11-apps \
    && rm -rf /var/lib/apt/lists/*

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
    && printf '\n%s\n' \
       'source /opt/ros/jazzy/setup.bash' \
       '[ -f /workspace/03_code/ros2_ws/install/setup.bash ] && source /workspace/03_code/ros2_ws/install/setup.bash' \
       >> /root/.bashrc

WORKDIR /workspace/03_code
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
