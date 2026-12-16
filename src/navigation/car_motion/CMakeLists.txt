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

install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/ugv/robot_ssh.py
  DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION}
)

install(FILES
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../config/tether_test6.json
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../config/tether_test7.json
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_car_motion.py)
  catkin_add_nosetests(test/test_orange_path.py)
endif()
