// Copyright 2026 DroneSwarming maintainers.
#include "swarm_interfaces/ros_process.hpp"
#include "mission_execution/mission_execution_node.hpp"

int main(int argc, char ** argv)
{
  return swarm_interfaces::ros_process::run<mission_execution::MissionExecutionNode>(
    argc, argv, "mission_execution");
}
