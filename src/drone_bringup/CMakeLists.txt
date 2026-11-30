cmake_minimum_required(VERSION 3.8)
project(drone_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

include(CTest)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  function(add_isolated_launch_test path)
    add_launch_test(
      "${path}"
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
      ENV "ROS_LOCALHOST_ONLY=1" "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST" "ROS_STATIC_PEERS="
      ${ARGN}
    )
  endfunction()
  add_isolated_launch_test(test/test_command_endpoints.py TIMEOUT 35)
  add_isolated_launch_test(test/test_planner_execution_flow.py TIMEOUT 60)
  add_isolated_launch_test(test/test_fleet_observe_launch.py TIMEOUT 35)
  add_test(
    NAME fleet_manifest
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_fleet_manifest.py"
  )
  add_test(
    NAME fleet_search_simulation
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/test_fleet_search_simulation.py"
  )
  set_tests_properties(fleet_manifest fleet_search_simulation PROPERTIES TIMEOUT 10)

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
