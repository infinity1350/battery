cmake_minimum_required(VERSION 3.0.2)
project(battery_monitor)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
)

catkin_package()

###########
## Install ##
###########

# Mark Python scripts for installation and ensure they are executable
catkin_install_python(PROGRAMS
  scripts/battery_monitor_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)