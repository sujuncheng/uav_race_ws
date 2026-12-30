cmake_minimum_required(VERSION 3.0.2)
project(race_mission)
find_package(catkin REQUIRED COMPONENTS
  rospy std_msgs std_srvs geometry_msgs sensor_msgs rosgraph_msgs mavros_msgs tf)
catkin_python_setup()
catkin_package()
catkin_install_python(PROGRAMS scripts/mission_node.py scripts/field_sim.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(PROGRAMS scripts/field_view.sh DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config worlds DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(${CMAKE_CURRENT_SOURCE_DIR}/../../tests TIMEOUT 240)
endif()
