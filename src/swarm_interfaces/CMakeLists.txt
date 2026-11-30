cmake_minimum_required(VERSION 3.8)
project(swarm_interfaces)

include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/ProjectWarnings.cmake")

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VehicleState.msg"
  "msg/GeographicPosition.msg"
  "msg/PeerStatus.msg"
  "msg/TrajectoryPoint.msg"
  "msg/SearchRegion.msg"
  "msg/TaskAssignment.msg"
  "msg/VictimReport.msg"
  "action/Takeoff.action"
  "action/NavigateTo.action"
  "action/Land.action"
  "action/OrbitPoint.action"
  "action/ExecuteWaypointMission.action"
  "action/FollowTrajectory.action"
  "action/ExecuteFlightPlan.action"
  "action/FlyMission.action"
  "srv/PlanFlight.srv"
  DEPENDENCIES geometry_msgs std_msgs
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_local_supervision test/test_local_supervision.cpp)
  target_compile_features(test_local_supervision PRIVATE cxx_std_17)
  target_include_directories(test_local_supervision PRIVATE include)
  enable_project_cpp_diagnostics(test_local_supervision)
endif()

ament_package()
