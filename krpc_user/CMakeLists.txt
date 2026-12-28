cmake_minimum_required(VERSION 3.0.2)
project(krpc_user)

## Compile as C++11
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  ib2_msgs
  krpc_ib2_msgs
  platform_msgs
  roscpp
  rospy
  geometry_msgs
  std_msgs
  sensor_msgs
  actionlib
  actionlib_msgs
  message_generation
  tf
)

## System dependencies
find_package(OpenCV REQUIRED)

################################################
## Declare ROS messages, services and actions ##
################################################

## To declare and build messages, services or actions from within this
## package, follow these steps:
## * Let MSG_DEP_SET be the set of packages whose message types you use in
##   your messages/services/actions (e.g. std_msgs, actionlib_msgs, ...).
## * In the file package.xml:
##   * add a build_depend tag for "message_generation"
##   * add a build_depend and a exec_depend tag for each package in MSG_DEP_SET
##   * If MSG_DEP_SET isn't empty the following dependency has been pulled in
##     but can be declared for certainty nonetheless:
##     * add a exec_depend tag for "message_runtime"
## * In this file (CMakeLists.txt):
##   * add "message_generation" and every package in MSG_DEP_SET to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * add "message_runtime" and every package in MSG_DEP_SET to
##     catkin_package(CATKIN_DEPENDS ...)
##   * uncomment the add_*_files sections below as needed
##     and list every .msg/.srv/.action file to be processed
##   * uncomment the generate_messages entry below
##   * add every package in MSG_DEP_SET to generate_messages(DEPENDENCIES ...)

## Generate messages in the 'msg' folder
add_message_files(
  FILES
  MotionMeasurement.msg
)

## Generate services in the 'srv' folder
# add_service_files(
#   FILES
#   Service1.srv
#   Service2.srv
# )

## Generate actions in the 'action' folder
## Generate messages
add_message_files(
  DIRECTORY msg
  FILES
  MarkerDetection.msg
  MarkerDetectionArray.msg
  MarkerPose.msg
)

## Generate actions
add_action_files(
  DIRECTORY action
  FILES
  move_to_target.action
  nudge_to_target.action
  look_at_aruco.action
)

## Generate messages and services
generate_messages(
  DEPENDENCIES
  actionlib_msgs
  geometry_msgs
  std_msgs
)

###################################
## Catkin specific configuration ##
###################################

catkin_package(
  CATKIN_DEPENDS
    ib2_msgs
    krpc_ib2_msgs
    platform_msgs
    roscpp
    rospy
    geometry_msgs
    std_msgs
    sensor_msgs
    actionlib
    actionlib_msgs
    message_runtime
    tf
)

###########
## Build ##
###########

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

## Install Python nodes
catkin_install_python(PROGRAMS
  scripts/user_template.py
  scripts/maestro.py
  scripts/mover.py
  scripts/pathfinder.py
  scripts/reporter.py
  scripts/motion_monitor.py
  scripts/aruco_detector.py
  scripts/observer.py
  scripts/marker_position_comparison.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## C++ executable
add_executable(user_template_node src/user_template_node.cpp)

add_dependencies(
  user_template_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(user_template_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)

#############
## Install ##
#############

install(TARGETS user_template_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

#############
## Testing ##
#############

# catkin_add_gtest(${PROJECT_NAME}-test test/test_user_template.cpp)
