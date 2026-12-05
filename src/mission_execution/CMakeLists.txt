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

add_library(mission_execution_core STATIC
  src/geographic_plan.cpp
  src/mission_execution_node.cpp
)
target_include_directories(mission_execution_core PUBLIC include)
target_compile_features(mission_execution_core PUBLIC cxx_std_17)
enable_project_cpp_diagnostics(mission_execution_core)
enable_project_cpp_logging(mission_execution_core)
ament_target_dependencies(mission_execution_core SYSTEM
  geometry_msgs rclcpp rclcpp_action rcutils swarm_interfaces
)
target_link_libraries(mission_execution_core swarm_geometry::swarm_geometry)

add_executable(mission_execution_node src/main.cpp)
enable_project_cpp_diagnostics(mission_execution_node)
enable_project_cpp_logging(mission_execution_node)
target_link_libraries(mission_execution_node mission_execution_core)

install(TARGETS mission_execution_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_command_authority test/test_command_authority.cpp TIMEOUT 90)
  enable_project_cpp_diagnostics(test_command_authority)
  enable_project_cpp_logging(test_command_authority)
  target_link_libraries(test_command_authority mission_execution_core)
endif()

ament_package()
