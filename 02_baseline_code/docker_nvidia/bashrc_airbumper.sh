# Sourced by every interactive shell in the airbumper container.
source /opt/ros/noetic/setup.bash
[ -f /catkin_ws/devel/setup.bash ] && source /catkin_ws/devel/setup.bash

export PX4_DIR=/root/PX4-Autopilot
source "$PX4_DIR/Tools/setup_gazebo.bash" "$PX4_DIR" "$PX4_DIR/build/px4_sitl_default" > /dev/null
export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$PX4_DIR:$PX4_DIR/Tools/sitl_gazebo"
export GAZEBO_PLUGIN_PATH="$GAZEBO_PLUGIN_PATH:/catkin_ws/devel/lib"
export QT_X11_NO_MITSHM=1

export AB_DIR=/workspace/repo/02_baseline_code
alias ab-build='$AB_DIR/docker_nvidia/build_ws.sh'
alias ab-demo='$AB_DIR/docker_nvidia/start_demo.sh'
