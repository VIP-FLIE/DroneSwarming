// Copyright 2026 DroneSwarming maintainers.
#include "swarm_interfaces/ros_process.hpp"
#include "vehicle_control/vehicle_control_node.hpp"

int main(int argc, char ** argv)
{
  return swarm_interfaces::ros_process::run<vehicle_control::VehicleControlNode>(
    argc, argv, "vehicle_control");
}
