// Copyright 2026 DroneSwarming maintainers.
#pragma once

#include <string>

#include <swarm_geometry/geography.hpp>
#include <swarm_interfaces/msg/vehicle_state.hpp>
#include <swarm_interfaces/srv/plan_flight.hpp>

namespace mission_execution
{

/// Checks the position, velocity, frame, and local/geographic agreement of one sample.
bool is_coherent_geographic_state(const swarm_interfaces::msg::VehicleState & state);

/// Returns the commissioned pad in WGS84 degrees and meters AMSL.
swarm_geometry::GlobalPosition landing_pad();

/// Checks the profile's settled-speed thresholds on one coherent sample.
bool is_settled_geographic_state(const swarm_interfaces::msg::VehicleState & state);

/// Confirms fresh-sample fields for a landed and disarmed vehicle within the pad limits.
bool is_grounded_at_pad(const swarm_interfaces::msg::VehicleState & state);

/// Confirms the vehicle is inside the guarded landing approach and retains Offboard.
bool is_above_landing_pad(const swarm_interfaces::msg::VehicleState & state);

/// Checks measured position, velocity, and authority for the completed stage.
bool confirms_geographic_stage(
  const swarm_interfaces::msg::VehicleState & state,
  const swarm_interfaces::msg::GeographicStep & step);

/// Validates all typed instructions before any child can receive a goal.
bool is_valid_geographic_plan(
  const swarm_interfaces::srv::PlanFlight::Response & plan,
  const swarm_interfaces::msg::VehicleState & starting_state,
  const std::string & vehicle_id, const std::string & site_profile, const std::string & plan_json,
  double maximum_plan_altitude_m, double maximum_plan_distance_m);

}  // namespace mission_execution
