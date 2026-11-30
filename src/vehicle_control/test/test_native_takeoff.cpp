// Copyright 2026 DroneSwarming maintainers.
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <swarm_interfaces/flight_capabilities.hpp>

#include "vehicle_control/native_takeoff.hpp"

namespace vehicle_control
{
namespace
{
using VehicleStatus = px4_msgs::msg::VehicleStatus;

TEST(NativeTakeoff, RequiresAnExplicitMatchingConfiguredHeight)
{
  const swarm_interfaces::FlightCapabilities standard =
    swarm_interfaces::FlightCapabilities::from_profile(true, "native");
  EXPECT_FALSE(standard.allows_takeoff(3.0));
  const swarm_interfaces::FlightCapabilities commissioned =
    swarm_interfaces::FlightCapabilities::from_profile(true, "native", 3.0);
  EXPECT_TRUE(commissioned.uses_native_takeoff());
  EXPECT_TRUE(commissioned.allows_takeoff(3.0));
  EXPECT_FALSE(commissioned.allows_takeoff(3.1));
  EXPECT_FALSE(commissioned.allows_takeoff(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_THROW(
    swarm_interfaces::FlightCapabilities::from_profile(true, "offboard_simulation", 3.0),
    std::invalid_argument);
  EXPECT_FALSE(swarm_interfaces::takeoff_heights_match(2.5, 3.0));
  EXPECT_TRUE(swarm_interfaces::takeoff_heights_match(3.0, 3.00001));
}

TEST(NativeTakeoff, RequiresFreshSettledHoldAtTheRequestedHeightInTheSameEpoch)
{
  VehicleTelemetry telemetry;
  telemetry.connection_epoch = 1;
  telemetry.status_valid = true;
  telemetry.land_state_valid = true;
  telemetry.position_valid = true;
  telemetry.velocity_valid = true;
  telemetry.preflight_checks_pass = true;
  telemetry.vehicle_type = VehicleStatus::VEHICLE_TYPE_ROTARY_WING;
  telemetry.geographic_position = GlobalPosition{47.0, 8.0, 500.0};
  telemetry.landed = true;
  EXPECT_TRUE(can_start_native_takeoff(telemetry));
  telemetry.preflight_checks_pass = false;
  EXPECT_FALSE(can_start_native_takeoff(telemetry));
  telemetry.navigation_state = VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF;
  telemetry.armed = true;
  telemetry.landed = false;
  telemetry.geographic_position->altitude_amsl_m = 503.0;
  EXPECT_EQ(
    observe_native_takeoff(telemetry, 1, 500.0, 3.0, 0.5, true, false),
    NativeTakeoffState::Waiting);
  telemetry.navigation_state = VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
  telemetry.velocity_enu[2] = 0.5;
  EXPECT_EQ(
    observe_native_takeoff(telemetry, 1, 500.0, 3.0, 0.5, true, false),
    NativeTakeoffState::Waiting);
  telemetry.velocity_enu[2] = 0.1;
  EXPECT_EQ(
    observe_native_takeoff(telemetry, 1, 500.0, 3.0, 0.5, true, true),
    NativeTakeoffState::SettledHold);
  EXPECT_EQ(
    observe_native_takeoff(telemetry, 2, 500.0, 3.0, 0.5, true, true),
    NativeTakeoffState::AuthorityLost);
  telemetry.navigation_state = VehicleStatus::NAVIGATION_STATE_AUTO_RTL;
  EXPECT_EQ(
    observe_native_takeoff(telemetry, 1, 500.0, 3.0, 0.5, true, true),
    NativeTakeoffState::AuthorityLost);
}

}  // namespace
}  // namespace vehicle_control
