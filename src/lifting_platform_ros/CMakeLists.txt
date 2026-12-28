cmake_minimum_required(VERSION 3.0.2)
project(lifting_platform_ros)

find_package(
  catkin REQUIRED
  COMPONENTS
    roscpp
    rospy
    std_msgs
    message_generation
    serial
)

################################################
## Declare ROS messages, services and actions ##
################################################

add_message_files(
  FILES
  frame.msg
  motion.msg
  position_ctrl.msg
  state.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

#

###################################
## catkin specific configuration ##
###################################

catkin_package(
  CATKIN_DEPENDS
    roscpp
    rospy
    std_msgs
    message_runtime
)

###########
## Build ##
###########

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(
  lifting_platform_ros_node
  src/lifting_platform_ros.cc
  src/lifting_platform_ros_pkg.cc
)

target_link_libraries(
  lifting_platform_ros_node
  ${catkin_LIBRARIES}
)

add_dependencies(
  lifting_platform_ros_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

#############
## Install ##
#############

install(
  TARGETS
  lifting_platform_ros_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(
  TARGETS
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(
  DIRECTORY include
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)

install(
  FILES
  launch/lifting_platform_ros.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
 )

#############
## Testing ##
#############

#
