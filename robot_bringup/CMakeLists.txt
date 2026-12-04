cmake_minimum_required(VERSION 3.0.2)
project(robot_bringup)

find_package(catkin REQUIRED)

catkin_package()

install(DIRECTORY launch docs
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(PROGRAMS
  scripts/wait_for_base.sh
  tools/bringup_check.sh
  tools/patch_joy_yaml.sh
  tools/port_preflight.sh
  tools/stop_all.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
