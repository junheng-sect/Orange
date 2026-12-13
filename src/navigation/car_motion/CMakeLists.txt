cmake_minimum_required(VERSION 3.0.2)
project(car_motion)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  actionlib_msgs
  message_generation
  rospy
  std_msgs
  std_srvs
)

catkin_python_setup()

add_service_files(
  FILES
  PlanCheck.srv
  PrepareMotion.srv
)

add_action_files(
  FILES
  GoTo.action
)

generate_messages(
  DEPENDENCIES
  actionlib_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS actionlib actionlib_msgs message_runtime rospy std_msgs std_srvs
)

catkin_install_python(PROGRAMS
  scripts/car_motion_node
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_car_motion.py)
  catkin_add_nosetests(test/test_orange_path.py)
endif()
