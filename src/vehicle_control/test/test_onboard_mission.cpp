// Copyright 2026 DroneSwarming maintainers.
#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>
#include <mavsdk/mavlink_include.hpp>

#include "onboard_mission_transfer.hpp"
#include "vehicle_control/onboard_mission.hpp"

#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

namespace vehicle_control
{
namespace
{
VehicleTelemetry reference()
{
  VehicleTelemetry telemetry;
  telemetry.position_valid = true;
  telemetry.xy_global = true;
  telemetry.z_global = true;
  telemetry.reference_latitude_deg = 47.0;
  telemetry.reference_longitude_deg = 8.0;
  telemetry.reference_altitude_amsl_m = 500.0;
  telemetry.position_enu = {10.0, 20.0, 1.0};
  telemetry.local_frame_revision = 7;
  telemetry.geographic_position = enu_to_global(
    telemetry.position_enu, telemetry.reference_latitude_deg, telemetry.reference_longitude_deg,
    telemetry.reference_altitude_amsl_m);
  return telemetry;
}

swarm_interfaces::action::FlyMission::Goal route()
{
  swarm_interfaces::action::FlyMission::Goal goal;
  goal.starting_position = swarm_geometry::to_message(*reference().geographic_position);
  goal.takeoff_position = goal.starting_position;
  goal.takeoff_position.altitude_amsl_m += 3.0;
  goal.waypoint_timeout_sec = 30.0F;
  goal.position_tolerance_m = 0.5F;
  goal.waypoint_positions.push_back(goal.takeoff_position);
  goal.waypoint_positions.back() = swarm_geometry::to_message(*enu_to_global(
    {3.0, 0.0, 3.0}, goal.starting_position.latitude_deg,
    goal.starting_position.longitude_deg, goal.starting_position.altitude_amsl_m));
  goal.land_after_waypoints = true;
  return goal;
}
}

TEST(OnboardPlan, EncodesGlobalTakeoffWaypointsAndLandingWithAmslAltitude)
{
  const OnboardPlan plan = build_onboard_plan(route(), reference(), 0.5);
  ASSERT_EQ(plan.items.size(), 3U);
  EXPECT_EQ(plan.items[0].command, MAV_CMD_NAV_TAKEOFF);
  EXPECT_EQ(plan.items[1].command, MAV_CMD_NAV_WAYPOINT);
  EXPECT_EQ(plan.items[2].command, MAV_CMD_NAV_LAND);
  EXPECT_EQ(plan.waypoint_indexes, std::vector<std::int32_t>({1}));
  for (std::size_t index = 0; index < plan.items.size(); ++index) {
    EXPECT_EQ(plan.items[index].seq, index);
    EXPECT_EQ(plan.items[index].frame, MAV_FRAME_GLOBAL);
    EXPECT_FLOAT_EQ(plan.items[index].z, 504.0F);
    EXPECT_EQ(plan.items[index].current, index == 0 ? 1U : 0U);
    EXPECT_EQ(plan.items[index].autocontinue, 1U);
  }
  const std::optional<GlobalPosition> expected = std::optional<GlobalPosition>(swarm_geometry::from_message(route().waypoint_positions[0]));
  ASSERT_TRUE(expected.has_value());
  EXPECT_NEAR(static_cast<double>(plan.items[1].x) / 1.0e7, expected->latitude_deg, 1.0e-7);
  EXPECT_NEAR(static_cast<double>(plan.items[1].y) / 1.0e7, expected->longitude_deg, 1.0e-7);
  EXPECT_FLOAT_EQ(plan.items[1].param2, 0.5F);
  EXPECT_TRUE(std::isnan(plan.items[1].param4));
}

TEST(OnboardPlan, AppliesCommissionedBoundsBeforeEncodingAndRechecksZeroDefaults)
{
  auto goal = route();
  EXPECT_NO_THROW(build_onboard_plan(goal, reference(), 0.5, {3.1, 3.1}));
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5, {2.5, 10.0}), std::invalid_argument);
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5, {5.0, 2.5}), std::invalid_argument);
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5, {5.0, 1000.1}), std::invalid_argument);

  goal.has_explicit_landing_position = true;
  goal.landing_position = swarm_geometry::to_message(*enu_to_global(
    {5.0, 0.0, 0.0}, goal.starting_position.latitude_deg,
    goal.starting_position.longitude_deg, goal.starting_position.altitude_amsl_m));
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5, {5.0, 4.0}), std::invalid_argument);
  EXPECT_NO_THROW(build_onboard_plan(goal, reference(), 0.5, {5.0, 6.0}));

  goal.position_tolerance_m = 0.0F;
  EXPECT_THROW(build_onboard_plan(goal, reference(), 1.0e-50), std::invalid_argument);
}

TEST(OnboardPlan, RoiIsClearedBeforeLandingAndProgressIndexesExcludeRoiItems)
{
  swarm_interfaces::action::FlyMission::Goal goal = route();
  goal.look_at_point_of_interest = true;
  goal.look_at_position = goal.takeoff_position;
  const OnboardPlan plan = build_onboard_plan(goal, reference(), 0.5);
  ASSERT_EQ(plan.items.size(), 5U);
  EXPECT_EQ(plan.items[1].command, MAV_CMD_DO_SET_ROI_LOCATION);
  EXPECT_EQ(plan.items[3].command, MAV_CMD_DO_SET_ROI_NONE);
  EXPECT_EQ(plan.items[4].command, MAV_CMD_NAV_LAND);
  EXPECT_EQ(plan.items[4].x, plan.items[2].x);
  EXPECT_EQ(plan.items[4].y, plan.items[2].y);
  EXPECT_EQ(plan.waypoint_indexes, std::vector<std::int32_t>({2}));
}

TEST(OnboardPlan, TakeoffOnlyRouteSupportsFiniteOrbitHandoffWithoutLanding)
{
  swarm_interfaces::action::FlyMission::Goal goal = route();
  goal.waypoint_positions.clear();
  goal.land_after_waypoints = false;
  const OnboardPlan plan = build_onboard_plan(goal, reference(), 0.5);
  ASSERT_EQ(plan.items.size(), 1U);
  EXPECT_TRUE(plan.waypoint_indexes.empty());
  EXPECT_EQ(plan.items[0].command, MAV_CMD_NAV_TAKEOFF);
}

TEST(OnboardPlan, RequiresFusedPositionIndependentOfLocalReference)
{
  VehicleTelemetry telemetry = reference();
  telemetry.geographic_position.reset();
  EXPECT_THROW(build_onboard_plan(route(), telemetry, 0.5), std::invalid_argument);
  telemetry = reference();
  ++telemetry.local_frame_revision;
  telemetry.xy_global = false;
  telemetry.reference_latitude_deg = std::numeric_limits<double>::quiet_NaN();
  EXPECT_NO_THROW(build_onboard_plan(route(), telemetry, 0.5));
}

TEST(OnboardPlan, RejectsNonfiniteAndOutOfBoundsInputs)
{
  swarm_interfaces::action::FlyMission::Goal goal = route();
  goal.waypoint_positions[0].latitude_deg = std::numeric_limits<double>::infinity();
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5), std::invalid_argument);
  goal = route();
  goal.waypoint_positions[0].latitude_deg = 48.0;
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5), std::invalid_argument);
  goal = route();
  goal.takeoff_position.altitude_amsl_m = 500.0;
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5), std::invalid_argument);
  goal = route();
  goal.waypoint_timeout_sec = std::numeric_limits<float>::quiet_NaN();
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5), std::invalid_argument);
  goal = route();
  goal.waypoint_positions.resize(257, goal.takeoff_position);
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5), std::invalid_argument);
}

TEST(OnboardPlan, EncodedTargetsRemainIdenticalAfterEstimatorOriginChanges)
{
  const swarm_interfaces::action::FlyMission::Goal goal = route();
  const OnboardPlan original = build_onboard_plan(goal, reference(), 0.5);
  VehicleTelemetry shifted = reference();
  shifted.reference_longitude_deg += 0.001;
  ++shifted.local_frame_revision;
  const std::optional<Position> shifted_local = global_to_enu(
    swarm_geometry::from_message(goal.starting_position),
    {shifted.reference_latitude_deg, shifted.reference_longitude_deg, shifted.reference_altitude_amsl_m});
  ASSERT_TRUE(shifted_local.has_value());
  shifted.position_enu = *shifted_local;
  const OnboardPlan rebuilt = build_onboard_plan(goal, shifted, 0.5);
  ASSERT_EQ(original.items.size(), rebuilt.items.size());
  for (std::size_t index = 0; index < original.items.size(); ++index) {
    EXPECT_EQ(original.items[index].x, rebuilt.items[index].x);
    EXPECT_EQ(original.items[index].y, rebuilt.items[index].y);
    EXPECT_EQ(original.items[index].z, rebuilt.items[index].z);
  }
}

TEST(OnboardPlan, MovementInvalidatesTheCapturedGeographicStart)
{
  VehicleTelemetry moved = reference();
  const GlobalPosition start = *moved.geographic_position;
  moved.geographic_position = enu_to_global(
    {2.0, 0.0, 0.0}, start.latitude_deg, start.longitude_deg, start.altitude_amsl_m);
  EXPECT_THROW(build_onboard_plan(route(), moved, 0.5), std::invalid_argument);
}

TEST(OnboardPlan, ProjectedTargetsAtTheExactDistanceLimitRemainAdmissible)
{
  swarm_interfaces::action::FlyMission::Goal goal = route();
  const std::optional<GlobalPosition> boundary = enu_to_global({1000.0, 0.0, 3.0},
    goal.starting_position.latitude_deg, goal.starting_position.longitude_deg,
    goal.starting_position.altitude_amsl_m);
  ASSERT_TRUE(boundary.has_value());
  goal.waypoint_positions[0] = swarm_geometry::to_message(*boundary);
  EXPECT_NO_THROW(build_onboard_plan(goal, reference(), 0.5));
  const std::optional<GlobalPosition> outside = enu_to_global({1000.01, 0.0, 3.0},
    goal.starting_position.latitude_deg, goal.starting_position.longitude_deg,
    goal.starting_position.altitude_amsl_m);
  ASSERT_TRUE(outside.has_value());
  goal.waypoint_positions[0] = swarm_geometry::to_message(*outside);
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5), std::invalid_argument);
}


TEST(OnboardPlan, EncodesExplicitLandingAsItsOwnFixedDestination)
{
  swarm_interfaces::action::FlyMission::Goal goal = route();
  goal.has_explicit_landing_position = true;
  goal.landing_position = goal.starting_position;
  const OnboardPlan plan = build_onboard_plan(goal, reference(), 0.5);
  ASSERT_EQ(plan.items.size(), 3U);
  EXPECT_EQ(plan.items.back().command, MAV_CMD_NAV_LAND);
  EXPECT_EQ(plan.items.back().x, plan.items.front().x);
  EXPECT_EQ(plan.items.back().y, plan.items.front().y);
  EXPECT_FLOAT_EQ(plan.items.back().z, 501.0F);
  EXPECT_NE(plan.items.back().y, plan.items[1].y);
  goal.landing_position.altitude_amsl_m -= 121.0;
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5), std::invalid_argument);
}

TEST(OnboardPlan, EmptyNativeLandingRequiresAnExplicitDestination)
{
  swarm_interfaces::action::FlyMission::Goal goal = route();
  goal.waypoint_positions.clear();
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5), std::invalid_argument);
  goal.has_explicit_landing_position = true;
  goal.landing_position = goal.starting_position;
  const OnboardPlan plan = build_onboard_plan(goal, reference(), 0.5);
  ASSERT_EQ(plan.items.size(), 2U);
  EXPECT_TRUE(plan.waypoint_indexes.empty());
  EXPECT_EQ(plan.items.back().command, MAV_CMD_NAV_LAND);
  goal.land_after_waypoints = false;
  EXPECT_THROW(build_onboard_plan(goal, reference(), 0.5), std::invalid_argument);
}

TEST(StoredMission, ComparesNormalizedCompositionAndRejectsReplacement)
{
  swarm_interfaces::action::FlyMission::Goal goal = route();
  goal.look_at_point_of_interest = true;
  goal.look_at_position = goal.takeoff_position;
  const OnboardPlan sent = build_onboard_plan(goal, reference(), 0.5);
  std::vector<mavsdk::MissionRaw::MissionItem> stored = sent.items;
  for (mavsdk::MissionRaw::MissionItem & item : stored) {
    item.current = item.seq == 1U ? 1U : 0U;
    if (item.frame == MAV_FRAME_GLOBAL) {
      item.frame = MAV_FRAME_GLOBAL_INT;
    }
  }
  stored[1].param4 = 0.0F;
  ASSERT_TRUE(matches_stored_mission(sent.items, stored));

  stored[2].x += 1;
  EXPECT_FALSE(matches_stored_mission(sent.items, stored));
  stored[2].x -= 1;
  stored[2].frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
  EXPECT_FALSE(matches_stored_mission(sent.items, stored));
  stored[2].frame = MAV_FRAME_GLOBAL_INT;
  stored[2].param2 += 0.01F;
  EXPECT_FALSE(matches_stored_mission(sent.items, stored));
  stored[2].param2 = sent.items[2].param2;
  stored.back().z = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(matches_stored_mission(sent.items, stored));
  stored.back().z = sent.items.back().z;
  stored.pop_back();
  EXPECT_FALSE(matches_stored_mission(sent.items, stored));
}

TEST(MissionProgress, RequiresNewActiveIndexZeroAndBoundIdentity)
{
  constexpr std::uint32_t plan_id = 7124;
  constexpr std::uint16_t item_count = 1;
  MissionProgress progress = advance_mission_progress(
    {}, {plan_id, 0, item_count, MISSION_STATE_COMPLETE}, plan_id, item_count, 0);
  EXPECT_EQ(progress.phase, MissionProgressPhase::AwaitingEntry);
  EXPECT_EQ(progress.selected_item, -1);
  progress = advance_mission_progress(
    progress, {plan_id, 0, item_count, MISSION_STATE_ACTIVE}, plan_id, item_count, 0);
  EXPECT_EQ(progress.phase, MissionProgressPhase::Active);
  EXPECT_EQ(progress.selected_item, 0);
  EXPECT_EQ(advance_mission_progress(
      progress, {plan_id + 1U, 0, item_count, MISSION_STATE_COMPLETE}, plan_id, item_count, 0).phase,
    MissionProgressPhase::Uncertain);
  EXPECT_EQ(advance_mission_progress(
      progress, {plan_id, 0, item_count, MISSION_STATE_COMPLETE}, plan_id, item_count, 0).phase,
    MissionProgressPhase::Complete);
}

TEST(MissionProgress, RejectsReplayCountChangesAndImpossibleTerminalPlacement)
{
  constexpr std::uint32_t plan_id = 7124;
  constexpr std::uint16_t item_count = 5;
  constexpr std::uint16_t final_position = 4;
  const MissionProgress initial = advance_mission_progress(
    {}, {plan_id, 0, item_count, MISSION_STATE_ACTIVE}, plan_id, item_count, final_position);
  const MissionProgress progress = advance_mission_progress(
    initial, {plan_id, 3, item_count, MISSION_STATE_ACTIVE}, plan_id, item_count, final_position);
  EXPECT_EQ(progress.phase, MissionProgressPhase::Active);
  EXPECT_EQ(progress.selected_item, 3);
  EXPECT_EQ(advance_mission_progress(
      {}, {plan_id, 1, item_count, MISSION_STATE_ACTIVE}, plan_id, item_count, final_position).phase,
    MissionProgressPhase::Uncertain);
  EXPECT_EQ(advance_mission_progress(
      progress, {plan_id, 2, item_count, MISSION_STATE_ACTIVE}, plan_id, item_count, final_position).phase,
    MissionProgressPhase::Uncertain);
  EXPECT_EQ(advance_mission_progress(
      progress, {plan_id, 4, 6, MISSION_STATE_COMPLETE}, plan_id, item_count, final_position).phase,
    MissionProgressPhase::Uncertain);
  EXPECT_EQ(advance_mission_progress(
      progress, {plan_id, 3, item_count, MISSION_STATE_COMPLETE}, plan_id, item_count, final_position).phase,
    MissionProgressPhase::Uncertain);
  EXPECT_EQ(advance_mission_progress(
      progress, {plan_id, 4, item_count, MISSION_STATE_COMPLETE}, plan_id, item_count, final_position).phase,
    MissionProgressPhase::Uncertain);
  const MissionProgress final_selected = advance_mission_progress(
    progress, {plan_id, 4, item_count, MISSION_STATE_ACTIVE}, plan_id, item_count, final_position);
  EXPECT_EQ(advance_mission_progress(
      final_selected, {plan_id, 4, item_count, MISSION_STATE_COMPLETE}, plan_id, item_count, final_position).phase,
    MissionProgressPhase::Complete);
  EXPECT_EQ(advance_mission_progress(
      progress, {plan_id, 4, item_count, MISSION_STATE_COMPLETE}, plan_id, item_count, 3).phase,
    MissionProgressPhase::Complete);
}


TEST(OnboardMissionStart, InterruptionAfterGroundArmingPreventsTheModeRequest)
{
  VehicleTelemetry before_arming;
  before_arming.connection_epoch = 8U;
  before_arming.navigation_state = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL;
  before_arming.status_valid = true;
  before_arming.land_state_valid = true;
  before_arming.landed = true;
  VehicleTelemetry after_arming = before_arming;
  after_arming.armed = true;

  const std::optional<CommandRequest> uninterrupted = onboard_mission_start_request(
    before_arming, after_arming, false);
  ASSERT_TRUE(uninterrupted);
  EXPECT_EQ(uninterrupted->command, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE);
  EXPECT_FALSE(onboard_mission_start_request(before_arming, after_arming, true));

  ++after_arming.connection_epoch;
  EXPECT_FALSE(onboard_mission_start_request(before_arming, after_arming, false));
}

TEST(OnboardMissionTransfer, LateCompletionOnlyUnblocksItsOwnTransfer)
{
  using Result = mavsdk::MissionRaw::Result;
  const MissionTransfer<Result> upload = make_mission_transfer<Result>();
  const MissionTransfer<Result> selection = make_mission_transfer<Result>();
  std::function<bool()> pending_transfer;
  unsigned int cancel_requests = 0;
  const std::function<Result()> cancel_upload = [&cancel_requests]() {
      ++cancel_requests;
      return Result::Success;
    };

  EXPECT_THROW(wait_for_transfer(upload.response, []() {return true;}, cancel_upload,
    pending_transfer, "Mission upload", std::chrono::seconds::zero()), std::runtime_error);
  EXPECT_EQ(cancel_requests, 1U);
  ASSERT_TRUE(pending_transfer);
  EXPECT_TRUE(pending_transfer());

  upload.complete(Result::Success);
  EXPECT_FALSE(pending_transfer());
  EXPECT_EQ(selection.response.wait_for(std::chrono::seconds::zero()), std::future_status::timeout);

  selection.complete(Result::Timeout);
  EXPECT_EQ(wait_for_transfer(selection.response, []() {return false;}, {}, pending_transfer,
    "First mission item selection"), Result::Timeout);
  EXPECT_FALSE(static_cast<bool>(pending_transfer));
}

}  // namespace vehicle_control
