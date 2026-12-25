# Air Bumper (original ROS 1 code) runtime image
#   Ubuntu 20.04 + CUDA 11.8 (for the GIE mapper) + ROS Noetic desktop-full (Gazebo 11)
#   + MAVROS + PX4-Autopilot v1.13.3 built for SITL with Gazebo Classic.
# Build:  ./run.sh build      (from 02_baseline_code/docker_nvidia/)
FROM nvidia/cuda:11.8.0-devel-ubuntu20.04

ENV DEBIAN_FRONTEND=noninteractive \
    TZ=Etc/UTC \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all

SHELL ["/bin/bash", "-c"]

# --- Base tools -------------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        curl gnupg2 lsb-release ca-certificates sudo git wget nano less \
        tmux xmlstarlet bc rsync unzip zip file \
    && rm -rf /var/lib/apt/lists/*

# --- ROS Noetic (desktop-full includes Gazebo 11 + gazebo_ros) + MAVROS --------
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
        > /etc/apt/sources.list.d/ros1.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-desktop-full \
        ros-noetic-mavros ros-noetic-mavros-extras ros-noetic-mavros-msgs \
        python3-catkin-tools python3-rosdep python3-pip \
        libgazebo11-dev libeigen3-dev libpcl-dev libboost-all-dev \
    && /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh \
    && rm -rf /var/lib/apt/lists/*

# --- PX4 v1.13.3 build dependencies (Tools/setup/ubuntu.sh, without NuttX) ---
RUN apt-get update && apt-get install -y --no-install-recommends \
        astyle build-essential cmake cppcheck g++ gcc gdb lcov libfuse2 \
        libxml2-dev libxml2-utils make ninja-build python3-dev python3-setuptools \
        python3-wheel shellcheck \
        gstreamer1.0-plugins-bad gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
        gstreamer1.0-plugins-ugly gstreamer1.0-libav libgstreamer-plugins-base1.0-dev \
        libimage-exiftool-perl libopencv-dev pkg-config protobuf-compiler \
        libprotobuf-dev libprotoc-dev \
    && rm -rf /var/lib/apt/lists/*

ARG PX4_TAG=v1.13.3
RUN git clone --branch ${PX4_TAG} --depth 1 --recurse-submodules --shallow-submodules -j8 \
        https://github.com/PX4/PX4-Autopilot.git /root/PX4-Autopilot \
    && pip3 install --no-cache-dir -r /root/PX4-Autopilot/Tools/setup/requirements.txt

# Build PX4 SITL + the Gazebo Classic plugins (sitl_gazebo). j limits RAM use.
# The shallow clone has no NuttX tags, which px_update_git_header.py needs even for SITL:
# add a placeholder tag (NuttX itself is not used by the SITL build).
ARG PX4_JOBS=8
RUN cd /root/PX4-Autopilot \
    && git -C platforms/nuttx/NuttX/nuttx tag nuttx-10.2.0 \
    && source /opt/ros/noetic/setup.bash \
    && GIT_SUBMODULES_ARE_EVIL=1 DONT_RUN=1 CMAKE_BUILD_PARALLEL_LEVEL=${PX4_JOBS} \
       make px4_sitl_default gazebo j=${PX4_JOBS}

# --- cuTT (GPU tensor transpose used by the GIE mapper) -------------------------
# The prebuilt libcutt in Collision-Aware-GIE-Mapping/lib only has GPU code up to sm_75
# and no PTX, so it cannot run on RTX 30xx/40xx. Build the source the GIE README names
# for Turing/Ampere/Ada (+ PTX for newer GPUs). The GIE CMakeLists links /opt/cutt/lib.
# cuTT uses the legacy __shfl intrinsics (not available for compute_70+), so, like its own
# Makefile does for sm_72/sm_75, compile from the compute_62 virtual arch to newer SASS.
ARG CUTT_COMMIT=8995df85eb63b3e97e7b5c661de8586a0ec72a83
RUN git clone -b uas https://gitee.com/jinxer000/cutt_lts.git /opt/cutt \
    && cd /opt/cutt && git checkout ${CUTT_COMMIT} \
    && rm -rf build lib bin && mkdir -p build lib bin \
    && make -j8 lib/libcutt.a GENCODE_FLAGS="\
        -gencode arch=compute_62,code=sm_75 \
        -gencode arch=compute_62,code=sm_86 \
        -gencode arch=compute_62,code=sm_89 \
        -gencode arch=compute_62,code=compute_62"

# --- Workspace + shell setup ---------------------------------------------------
# The repo is mounted at /workspace/repo; /catkin_ws is a named Docker volume.
RUN rosdep init || true
COPY entrypoint.sh /entrypoint.sh
COPY bashrc_airbumper.sh /etc/bashrc_airbumper.sh
RUN chmod +x /entrypoint.sh \
    && echo "source /etc/bashrc_airbumper.sh" >> /root/.bashrc

WORKDIR /root
ENTRYPOINT ["/entrypoint.sh"]
CMD ["sleep", "infinity"]
