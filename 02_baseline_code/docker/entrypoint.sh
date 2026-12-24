#!/usr/bin/env bash
set -e

source /opt/ros/noetic/setup.bash
if [ -f /root/catkin_ws/devel/setup.bash ]; then
    source /root/catkin_ws/devel/setup.bash
fi

if [ -f /root/PX4-Autopilot/Tools/setup_gazebo.bash ]; then
    source /root/PX4-Autopilot/Tools/setup_gazebo.bash \
        /root/PX4-Autopilot \
        /root/PX4-Autopilot/build/px4_sitl_default >/dev/null
fi

export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:/root/PX4-Autopilot:/root/PX4-Autopilot/Tools/sitl_gazebo"
export GAZEBO_PLUGIN_PATH="${GAZEBO_PLUGIN_PATH}:/root/catkin_ws/devel/lib"

exec "$@"
