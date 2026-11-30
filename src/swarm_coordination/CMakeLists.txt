cmake_minimum_required(VERSION 3.8)
project(swarm_coordination)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(swarm_geometry REQUIRED)
find_package(swarm_interfaces REQUIRED)

include(CTest)

ament_python_install_package(${PROJECT_NAME})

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
endif()

ament_package()
