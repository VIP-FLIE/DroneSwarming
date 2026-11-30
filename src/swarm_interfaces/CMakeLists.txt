cmake_minimum_required(VERSION 3.8)
project(swarm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VehicleState.msg"
  "msg/GeographicPosition.msg"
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
ament_package()
