cmake_minimum_required(VERSION 3.8)
project(swarm_coordination)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(swarm_geometry REQUIRED)
find_package(swarm_interfaces REQUIRED)

include(CTest)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/peer_status_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(
    NAME peer_observations
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_peer_observations.py"
  )
  add_test(
    NAME sector_coordination
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_sector_coordination.py"
  )
  set_tests_properties(peer_observations sector_coordination PROPERTIES TIMEOUT 10)
  add_test(
    NAME peer_transport
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_peer_transport.py"
  )
  set_tests_properties(peer_transport PROPERTIES
    TIMEOUT 15
    ENVIRONMENT "ROS_DOMAIN_ID=81;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_STATIC_PEERS="
  )
endif()

ament_package()
