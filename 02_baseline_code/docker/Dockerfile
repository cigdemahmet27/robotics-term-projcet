# Ubuntu 20.04 + ROS 1 Noetic + PX4-Autopilot v1.13 SITL + Gazebo 11 + Air Bumper
# Runs on CPU / Intel Mesa OpenGL (no NVIDIA GPU required).
# Collision-Aware-GIE-Mapping (CUDA-only) is intentionally excluded from this image.

FROM osrf/ros:noetic-desktop-full

ARG DEBIAN_FRONTEND=noninteractive
ARG BUILD_JOBS=3
ARG PX4_TAG=v1.13.3

SHELL ["/bin/bash", "-c"]

# 1. System tools, MAVROS, Mesa OpenGL (for Intel/AMD/software Gazebo rendering),
#    and PX4 v1.13 SITL + Gazebo build dependencies.
RUN apt-get update && apt-get install -y --no-install-recommends \
    astyle \
    build-essential \
    ca-certificates \
    cmake \
    curl \
    file \
    gdb \
    git \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-ugly \
    iputils-ping \
    libeigen3-dev \
    libgazebo11-dev \
    libgl1-mesa-dri \
    libgl1-mesa-glx \
    libglu1-mesa \
    libgstreamer-plugins-base1.0-dev \
    libgstreamer1.0-dev \
    libopencv-dev \
    libprotobuf-dev \
    libprotoc-dev \
    libxml2-dev \
    libxml2-utils \
    mesa-utils \
    nano \
    net-tools \
    ninja-build \
    protobuf-compiler \
    psmisc \
    python3-catkin-tools \
    python3-dev \
    python3-pip \
    python3-rosdep \
    python3-setuptools \
    python3-wheel \
    ros-noetic-gazebo-plugins \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-mavros \
    ros-noetic-mavros-extras \
    ros-noetic-mavros-msgs \
    rsync \
    tmux \
    tmuxinator \
    unzip \
    wget \
    x11-apps \
    xmlstarlet \
    zip \
    && rm -rf /var/lib/apt/lists/*

# 2. GeographicLib datasets required by MAVROS
RUN /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh

# 3. Python dependencies for PX4 v1.13 (pin empy==3.3.4 for ROS 1 / PX4 v1.13 compatibility)
RUN pip3 install --no-cache-dir \
    cerberus \
    empy==3.3.4 \
    future \
    jinja2 \
    jsonschema \
    kconfiglib \
    lxml \
    numpy \
    packaging \
    pkgconfig \
    pyros-genmsg \
    pyserial \
    pyulog \
    pyyaml \
    toml

# 4. Clone PX4-Autopilot v1.13 and overlay Air Bumper's simulation world/models/launch files
RUN git clone --branch "${PX4_TAG}" --depth 1 https://github.com/PX4/PX4-Autopilot.git /root/PX4-Autopilot \
    && cd /root/PX4-Autopilot \
    && git submodule update --init --recursive

COPY air_bumper/simulation/PX4-Autopilot/ /root/PX4-Autopilot/
COPY docker/imu_gazebo/ /root/PX4-Autopilot/Tools/sitl_gazebo/models/imu_gazebo/

# Upstream px4_air_bumper.launch uses XTDrone UDP ports (24540/34580);
# patch the container's copy to vanilla PX4 v1.13 SITL ports (14540/14580).
RUN sed -i 's|udp://:24540@localhost:34580|udp://:14540@localhost:14580|g' \
    /root/PX4-Autopilot/launch/px4_air_bumper.launch

# 5. Build PX4 SITL and Gazebo Classic plugins (parallelism capped for 8 GB laptops)
RUN cd /root/PX4-Autopilot \
    && DONT_RUN=1 CMAKE_BUILD_PARALLEL_LEVEL=${BUILD_JOBS} \
       make -j${BUILD_JOBS} px4_sitl_default gazebo

# 6. Set up catkin workspace with air_bumper and velodyne_simulator
RUN mkdir -p /root/catkin_ws/src
COPY air_bumper/ /root/catkin_ws/src/air_bumper/
RUN mv /root/catkin_ws/src/air_bumper/simulation/velodyne_simulator /root/catkin_ws/src/velodyne_simulator \
    && rm -rf /root/catkin_ws/src/air_bumper/simulation

# Upstream air_bumper/CMakeLists.txt omits add_dependencies on generated message headers
# (CostMap.h, activity_pose.h, confirmation.h), causing parallel builds to race.
RUN printf '\n%s\n' \
    'add_dependencies(grad_recover ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})' \
    'add_dependencies(grad_recover_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})' \
    'add_dependencies(air_bumper ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})' \
    'add_dependencies(air_bumper_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})' \
    >> /root/catkin_ws/src/air_bumper/CMakeLists.txt \
    && source /opt/ros/noetic/setup.bash \
    && cd /root/catkin_ws \
    && catkin build -j${BUILD_JOBS}

# 7. Install MAVROS offboard bridge helper and container entrypoint
COPY docker/mavros_bridge.py /usr/local/bin/mavros_bridge.py
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /usr/local/bin/mavros_bridge.py /entrypoint.sh

# Auto-source ROS, catkin_ws, and PX4 Gazebo paths in interactive shells (e.g., docker exec)
RUN printf '\n%s\n' \
    'source /opt/ros/noetic/setup.bash' \
    'source /root/catkin_ws/devel/setup.bash' \
    'source /root/PX4-Autopilot/Tools/setup_gazebo.bash /root/PX4-Autopilot /root/PX4-Autopilot/build/px4_sitl_default >/dev/null' \
    'export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:/root/PX4-Autopilot:/root/PX4-Autopilot/Tools/sitl_gazebo"' \
    'export GAZEBO_PLUGIN_PATH="${GAZEBO_PLUGIN_PATH}:/root/catkin_ws/devel/lib"' \
    >> /root/.bashrc

WORKDIR /root/catkin_ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
