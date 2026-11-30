// Copyright 2026 DroneSwarming maintainers.
#include <chrono>

#include <gtest/gtest.h>
#include <px4_msgs/msg/vehicle_status.hpp>

#include "vehicle_control/local_authority.hpp"

namespace vehicle_control
{
namespace
{
using VehicleStatus = px4_msgs::msg::VehicleStatus;
using Clock = std::chrono::steady_clock;
constexpr Clock::time_point now{std::chrono::seconds(1)};

/// Provides explicit healthy airborne telemetry from one PX4 connection.
VehicleTelemetry healthy_telemetry()
{
  VehicleTelemetry telemetry;
  telemetry.position_valid = true;
  telemetry.velocity_valid = true;
  telemetry.yaw_valid = true;
  telemetry.status_valid = true;
  telemetry.land_state_valid = true;
  telemetry.armed = true;
  telemetry.connection_epoch = 1;
  telemetry.local_frame_revision = 4;
  telemetry.heading_revision = 2;
  telemetry.navigation_state = VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
  return telemetry;
}

/// Provides an unexpired local operation in its current frame.
LocalAuthority entering_offboard()
{
  LocalAuthority state;
  state.phase = LocalPhase::Prestream;
  state.entry_mode = VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
  state.connection_epoch = 1;
  state.frame_revision = 4;
  state.operation_deadline = now + std::chrono::seconds(20);
  state.prestream_deadline = now + std::chrono::seconds(3);
  return state;
}

TEST(LocalAuthority, RequiresGuardedOffboardHandoffBeforeMotion)
{
  LocalAuthority state = entering_offboard();
  VehicleTelemetry telemetry = healthy_telemetry();
  EXPECT_EQ(evaluate_local_authority(state, telemetry, true, now), LocalPhase::Prestream);
  telemetry.offboard = true;
  telemetry.navigation_state = VehicleStatus::NAVIGATION_STATE_OFFBOARD;
  EXPECT_EQ(evaluate_local_authority(state, telemetry, true, now), LocalPhase::Revoked);
  state.phase = LocalPhase::Entering;
  EXPECT_EQ(evaluate_local_authority(state, telemetry, true, now), LocalPhase::Revoked);
  state.phase = LocalPhase::OffboardHandoff;
  EXPECT_EQ(evaluate_local_authority(state, telemetry, true, now), LocalPhase::Motion);
  EXPECT_EQ(evaluate_local_authority(state, telemetry, false, now), LocalPhase::Revoked);
  EXPECT_EQ(
    evaluate_local_authority(state, telemetry, true, state.prestream_deadline), LocalPhase::Revoked);
}

TEST(LocalAuthority, RevokesHoldOnTelemetryOrOwnershipLoss)
{
  LocalAuthority state = entering_offboard();
  state.phase = LocalPhase::Hold;
  state.requires_velocity = true;
  state.heading_revision = 2U;
  VehicleTelemetry telemetry = healthy_telemetry();
  telemetry.offboard = true;
  telemetry.navigation_state = VehicleStatus::NAVIGATION_STATE_OFFBOARD;
  EXPECT_EQ(evaluate_local_authority(state, telemetry, true, now), LocalPhase::Hold);
  EXPECT_EQ(evaluate_local_authority(state, telemetry, false, now), LocalPhase::Revoked);
  telemetry.land_state_valid = false;
  EXPECT_EQ(evaluate_local_authority(state, telemetry, true, now), LocalPhase::Revoked);
  telemetry.land_state_valid = true;
  telemetry.heading_revision = 3U;
  EXPECT_EQ(evaluate_local_authority(state, telemetry, true, now), LocalPhase::Revoked);
  telemetry.heading_revision = 2U;
  telemetry.connection_epoch = 2U;
  EXPECT_EQ(evaluate_local_authority(state, telemetry, true, now), LocalPhase::Revoked);
  telemetry.connection_epoch = 1U;
  telemetry.local_frame_revision = 5U;
  EXPECT_EQ(evaluate_local_authority(state, telemetry, true, now), LocalPhase::Revoked);
}

TEST(LocalAuthority, RevokedPhaseCannotReenterOffboard)
{
  LocalAuthority state = entering_offboard();
  state.phase = LocalPhase::Motion;
  VehicleTelemetry telemetry = healthy_telemetry();
  telemetry.navigation_state = VehicleStatus::NAVIGATION_STATE_AUTO_RTL;
  state.phase = evaluate_local_authority(state, telemetry, true, now);
  ASSERT_EQ(state.phase, LocalPhase::Revoked);
  telemetry.navigation_state = VehicleStatus::NAVIGATION_STATE_OFFBOARD;
  telemetry.offboard = true;
  EXPECT_EQ(evaluate_local_authority(state, telemetry, true, now), LocalPhase::Revoked);
}

}  // namespace
}  // namespace vehicle_control
