cmake_minimum_required(VERSION 3.8)
project(drone_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

include(CTest)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(
    NAME command_endpoints
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_command_endpoints.py"
  )
  set_tests_properties(command_endpoints PROPERTIES TIMEOUT 35)
  add_test(
    NAME planner_execution_flow
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_planner_execution_flow.py"
  )
  set_tests_properties(planner_execution_flow PROPERTIES TIMEOUT 60)
  set_tests_properties(command_endpoints planner_execution_flow
    PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=79"
  )
  add_test(
    NAME fleet_manifest
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_fleet_manifest.py"
  )
  add_test(
    NAME fleet_observe_launch
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_fleet_observe_launch.py"
  )
  set_tests_properties(fleet_manifest PROPERTIES TIMEOUT 10)
  set_tests_properties(fleet_observe_launch PROPERTIES
    TIMEOUT 35
    ENVIRONMENT "ROS_DOMAIN_ID=80;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST;ROS_STATIC_PEERS="
  )

  unset(RUFF_EXECUTABLE CACHE)
  find_program(RUFF_EXECUTABLE NAMES ruff)
  if(NOT RUFF_EXECUTABLE)
    message(FATAL_ERROR
      "Ruff is required to lint ROS launch files when BUILD_TESTING is enabled; install the project-pinned version or set BUILD_TESTING=OFF"
    )
  endif()

  add_test(
    NAME lint_launch_python
    COMMAND "${RUFF_EXECUTABLE}" check
      --config "${CMAKE_CURRENT_SOURCE_DIR}/ruff.toml"
      "${CMAKE_CURRENT_SOURCE_DIR}/launch"
      "${CMAKE_CURRENT_SOURCE_DIR}/drone_bringup"
  )
  add_test(
    NAME format_launch_python
    COMMAND "${RUFF_EXECUTABLE}" format --check
      --config "${CMAKE_CURRENT_SOURCE_DIR}/ruff.toml"
      "${CMAKE_CURRENT_SOURCE_DIR}/launch"
      "${CMAKE_CURRENT_SOURCE_DIR}/drone_bringup"
  )
  set_tests_properties(
    lint_launch_python format_launch_python
    PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  )
endif()

ament_package()
