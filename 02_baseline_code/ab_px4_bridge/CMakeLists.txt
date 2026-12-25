cmake_minimum_required(VERSION 3.0.2)
project(ab_px4_bridge)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/px4_bridge.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
