cmake_minimum_required(VERSION 3.0.2)
project(multi_robot_monitor)

find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
  std_msgs
  diagnostic_msgs
  rosgraph_msgs
)

catkin_package(
  CATKIN_DEPENDS
    rospy
    sensor_msgs
    std_msgs
    diagnostic_msgs
    rosgraph_msgs
)

catkin_install_python(
  PROGRAMS
    scripts/monitor_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config/ launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
