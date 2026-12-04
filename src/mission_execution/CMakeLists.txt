cmake_minimum_required(VERSION 3.8)
project(mission_execution)

include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/ProjectWarnings.cmake")
include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/ProjectLogging.cmake")

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rcutils REQUIRED)
find_package(swarm_interfaces REQUIRED)
find_package(swarm_geometry REQUIRED)

add_executable(mission_execution_node
  src/geographic_plan.cpp
  src/geometry.cpp
  src/main.cpp
  src/mission_execution_node.cpp
)
target_include_directories(mission_execution_node PRIVATE include)
target_compile_features(mission_execution_node PRIVATE cxx_std_17)
enable_project_cpp_diagnostics(mission_execution_node)
enable_project_cpp_logging(mission_execution_node)
ament_target_dependencies(mission_execution_node SYSTEM
  geometry_msgs rclcpp rclcpp_action rcutils swarm_interfaces
)

target_link_libraries(mission_execution_node swarm_geometry::swarm_geometry)

install(TARGETS mission_execution_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_geometry test/test_geometry.cpp src/geometry.cpp)
  target_compile_features(test_geometry PRIVATE cxx_std_17)
  enable_project_cpp_diagnostics(test_geometry)
  ament_target_dependencies(test_geometry SYSTEM geometry_msgs)
  target_include_directories(test_geometry PRIVATE include)

  ament_add_gtest(test_command_authority
    test/test_command_authority.cpp src/mission_execution_node.cpp src/geometry.cpp src/geographic_plan.cpp
    TIMEOUT 90
  )
  target_compile_features(test_command_authority PRIVATE cxx_std_17)
  enable_project_cpp_diagnostics(test_command_authority)
  enable_project_cpp_logging(test_command_authority)
  ament_target_dependencies(test_command_authority SYSTEM
    geometry_msgs rclcpp rclcpp_action rcutils swarm_interfaces
  )
  target_include_directories(test_command_authority PRIVATE include)
  target_link_libraries(test_command_authority swarm_geometry::swarm_geometry)
endif()

ament_package()
