#!/bin/bash
# Builds the catkin workspace inside the container. Usage: ab-build [--no-gie]
set -e
source /opt/ros/noetic/setup.bash
cd /catkin_ws
if [ "$1" = "--no-gie" ]; then
    # Without an NVIDIA GPU: skip the CUDA mapper
    catkin config --blacklist GIE
else
    catkin config --no-blacklist
fi
catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release
catkin build -j8 --no-status
echo "Done. Run: source /catkin_ws/devel/setup.bash"
