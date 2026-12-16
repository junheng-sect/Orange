cmake_minimum_required(VERSION 3.0.2)
project(drone_inspection)
find_package(catkin REQUIRED)
catkin_python_setup()
catkin_package()
install(PROGRAMS scripts/run_mission DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config missions launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(PROGRAMS lib/bringup.sh DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/lib)

install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../../config/ov13855_camera_tf.yaml
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config)
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/uav/scan_order.py
        DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_localization.py)
  catkin_add_nosetests(test/test_config.py)
endif()
