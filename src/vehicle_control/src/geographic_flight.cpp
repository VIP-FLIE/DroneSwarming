// Copyright 2026 DroneSwarming maintainers.
#include "vehicle_control/vehicle_control_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <swarm_geometry/site_profile.hpp>

namespace vehicle_control
{
namespace
{

namespace profile = swarm_geometry::solo_site;
using Clock = std::chrono::steady_clock;
using Seconds = std::chrono::duration<double>;
using Micros = std::chrono::duration<double, std::micro>;
using Status = px4_msgs::msg::VehicleStatus;

constexpr GlobalPosition pad{
  profile::pad_latitude_deg, profile::pad_longitude_deg, profile::pad_altitude_amsl_m};
constexpr std::chrono::milliseconds poll_interval(25);
constexpr std::chrono::milliseconds feedback_interval(200);
constexpr std::chrono::milliseconds prestream_duration(1100);
constexpr float custom_mode_enabled = 1.0F;
constexpr float offboard_custom_mode = 6.0F;
constexpr float auto_custom_mode = 4.0F;
constexpr float auto_loiter_sub_mode = 3.0F;
constexpr float arm_command_value = 1.0F;
constexpr double approach_radius_m = 2.0 * profile::horizontal_arrival_tolerance_m;

/// Converts bounded positive durations into steady-clock deadlines.
Clock::time_point deadline_after(const double duration_sec)
{
  return Clock::now() + std::chrono::duration_cast<Clock::duration>(Seconds(duration_sec));
}

/// Applies the horizontal and vertical settled speed thresholds.
bool is_settled(const Position & velocity)
{
  return std::hypot(velocity[0], velocity[1]) <= profile::horizontal_settling_speed_mps &&
         std::abs(velocity[2]) <= profile::vertical_settling_speed_mps;
}

/// Provides the observed and commanded bounds, including the pad's climb and descent column.
bool is_in_volume(const Position & position)
{
  const bool is_inside_rectangle = position[0] >= profile::minimum_east_m &&
    position[0] <= profile::maximum_east_m && position[1] >= profile::minimum_north_m &&
    position[1] <= profile::maximum_north_m;
  const bool is_inside_column = std::hypot(position[0], position[1]) <= profile::touchdown_radius_m;
  return is_inside_rectangle &&
         position[2] >= -profile::maximum_ground_altitude_error_m &&
         position[2] <= profile::maximum_cruise_altitude_amsl_m - pad.altitude_amsl_m &&
         (is_inside_column || position[2] >=
         profile::minimum_cruise_altitude_amsl_m - pad.altitude_amsl_m -
         profile::vertical_arrival_tolerance_m);
}

/// Limits the next commanded speed by braking distance and the per-axis speed cap.
double braking_speed(const double remaining_m, const double acceleration_mps2,
  const double maximum_speed_mps, const double interval_sec)
{
  const double speed_change_mps = acceleration_mps2 * interval_sec;
  return std::min(maximum_speed_mps,
    std::sqrt(2.0 * acceleration_mps2 * remaining_m + speed_change_mps * speed_change_mps) -
    speed_change_mps);
}

/// Advances a horizontal vector and vertical axis without position or velocity steps.
void pace(
  Position & position, Position & velocity, const std::optional<Position> & target,
  const double interval_sec)
{
  Position desired_velocity{};
  if (target) {
    const double east_error_m = (*target)[0] - position[0];
    const double north_error_m = (*target)[1] - position[1];
    const double remaining_horizontal_m = std::hypot(east_error_m, north_error_m);
    if (remaining_horizontal_m > 0.0) {
      const double horizontal_speed_mps = braking_speed(
        remaining_horizontal_m, profile::maximum_horizontal_acceleration_mps2,
        profile::maximum_horizontal_speed_mps, interval_sec);
      desired_velocity[0] = horizontal_speed_mps * east_error_m / remaining_horizontal_m;
      desired_velocity[1] = horizontal_speed_mps * north_error_m / remaining_horizontal_m;
    }
    const double vertical_error_m = (*target)[2] - position[2];
    desired_velocity[2] = std::copysign(braking_speed(
      std::abs(vertical_error_m), profile::maximum_vertical_acceleration_mps2,
      profile::maximum_vertical_speed_mps, interval_sec), vertical_error_m);
  }
  const double east_change_mps = desired_velocity[0] - velocity[0];
  const double north_change_mps = desired_velocity[1] - velocity[1];
  const double horizontal_change_mps = std::hypot(east_change_mps, north_change_mps);
  const double horizontal_limit_mps = profile::maximum_horizontal_acceleration_mps2 * interval_sec;
  const double horizontal_scale = horizontal_change_mps > horizontal_limit_mps ?
    horizontal_limit_mps / horizontal_change_mps : 1.0;
  const double vertical_limit_mps = profile::maximum_vertical_acceleration_mps2 * interval_sec;
  const Position next_velocity{
    velocity[0] + east_change_mps * horizontal_scale,
    velocity[1] + north_change_mps * horizontal_scale,
    velocity[2] + std::clamp(
      desired_velocity[2] - velocity[2], -vertical_limit_mps, vertical_limit_mps)};
  for (std::size_t axis = 0; axis < position.size(); ++axis) {
    position[axis] += (velocity[axis] + next_velocity[axis]) * 0.5 * interval_sec;
  }
  velocity = next_velocity;
}

/// Publishes one terminal result after the worker releases command ownership.
template<typename Handle, typename Result>
void report(const std::shared_ptr<Handle> & handle, const std::shared_ptr<Result> & result)
{
  if (handle->is_canceling()) {
    result->success = false;
    result->geographic_completion_valid = false;
    result->message = "Geographic stage canceled";
    handle->canceled(result);
  } else if (result->success) {
    handle->succeed(result);
  } else {
    handle->abort(result);
  }
}

}  // namespace

bool VehicleControlNode::has_fresh_geographic_state(const VehicleTelemetry & telemetry) const
{
  const Clock::duration position_age = Clock::now() - telemetry.position_received;
  return has_fresh_control_telemetry(telemetry, true) && telemetry.source_epoch != 0U &&
         telemetry.source_sample_time_usec != 0U && telemetry.velocity_valid &&
         position_age <= Seconds(profile::maximum_position_sample_gap_sec) &&
         geographic_position(telemetry).has_value();
}

bool VehicleControlNode::can_reserve_geographic(
  const GoalKind kind, const GlobalPosition & target, const VehicleTelemetry & telemetry) const
{
  if (!has_fresh_geographic_state(telemetry) || telemetry.failsafe ||
    telemetry.vehicle_type != Status::VEHICLE_TYPE_ROTARY_WING || telemetry.in_transition_mode)
  {
    return false;
  }
  const std::optional<Position> requested = swarm_geometry::global_to_enu(target, pad);
  const std::optional<Position> current =
    swarm_geometry::global_to_enu(*geographic_position(telemetry), pad);
  if (!requested || !current || !is_in_volume(*current)) {
    return false;
  }
  const bool is_pad_target =
    std::hypot((*requested)[0], (*requested)[1]) <= swarm_geometry::projection_tolerance_m;
  const double horizontal_error_m = std::hypot((*current)[0], (*current)[1]);
  const bool is_cruise_target = target.altitude_amsl_m >= profile::minimum_cruise_altitude_amsl_m &&
    target.altitude_amsl_m <= profile::maximum_cruise_altitude_amsl_m;
  if (kind == GoalKind::Takeoff) {
    return !telemetry.armed && telemetry.landed && !telemetry.offboard &&
           telemetry.preflight_checks_pass && is_pad_target && is_cruise_target &&
           horizontal_error_m <= profile::maximum_start_horizontal_error_m &&
           std::abs((*current)[2]) <= profile::maximum_ground_altitude_error_m &&
           is_settled(telemetry.velocity_enu);
  }
  if (!stream_requested_ || !stream_mode_established_ || !geographic_motion_ ||
    geographic_motion_->source_epoch != telemetry.source_epoch ||
    !telemetry.armed || !telemetry.offboard || telemetry.landed)
  {
    return false;
  }
  if (kind == GoalKind::Land) {
    return is_pad_target && std::abs((*requested)[2]) <= swarm_geometry::projection_tolerance_m &&
           horizontal_error_m <= approach_radius_m &&
           std::hypot(geographic_motion_->position_site[0], geographic_motion_->position_site[1]) <=
           approach_radius_m && is_settled(geographic_motion_->velocity_site) &&
           (*current)[2] >= profile::minimum_cruise_altitude_amsl_m - pad.altitude_amsl_m -
           profile::vertical_arrival_tolerance_m && is_settled(telemetry.velocity_enu);
  }
  return is_cruise_target &&
         (*requested)[0] >= profile::minimum_east_m + profile::containment_margin_m &&
         (*requested)[0] <= profile::maximum_east_m - profile::containment_margin_m &&
         (*requested)[1] >= profile::minimum_north_m + profile::containment_margin_m &&
         (*requested)[1] <= profile::maximum_north_m - profile::containment_margin_m;
}

bool VehicleControlNode::has_geographic_authority(const VehicleTelemetry & telemetry)
{
  std::lock_guard<std::mutex> lock(control_mutex_);
  return stream_requested_ && geographic_motion_ &&
         geographic_motion_->source_epoch == telemetry.source_epoch &&
         has_fresh_geographic_state(telemetry) && !telemetry.failsafe &&
         (stream_mode_established_ ? telemetry.offboard :
         (telemetry.navigation_state == geographic_motion_->initial_navigation_state ||
         (geographic_motion_->offboard_entry_requested && telemetry.offboard))) &&
         (telemetry.armed ? geographic_motion_->arming_requested : !stream_seen_armed_);
}

void VehicleControlNode::revoke_stream()
{
  stream_requested_ = false;
  stream_mode_established_ = false;
  stream_seen_armed_ = false;
  geographic_motion_.reset();
}

void VehicleControlNode::set_geographic_target(const GlobalPosition & target)
{
  std::lock_guard<std::mutex> lock(control_mutex_);
  if (geographic_motion_) {
    geographic_motion_->target = target;
  }
}

void VehicleControlNode::brake_geographic_motion()
{
  const VehicleTelemetry current = px4_adapter_->telemetry();
  std::lock_guard<std::mutex> lock(control_mutex_);
  if (!stream_requested_ || !geographic_motion_) {
    return;
  }
  if (!has_fresh_geographic_state(current) || !current.offboard || !current.armed ||
    current.failsafe || !stream_mode_established_ || !geographic_motion_->arming_requested ||
    current.source_epoch != geographic_motion_->source_epoch)
  {
    revoke_stream();
    return;
  }
  geographic_motion_->target.reset();
}

std::optional<Position> VehicleControlNode::geographic_setpoint(const VehicleTelemetry & telemetry)
{
  GeographicMotion & motion = *geographic_motion_;
  if (!has_fresh_geographic_state(telemetry)) {
    return std::nullopt;
  }
  const GlobalPosition current = *geographic_position(telemetry);
  const std::optional<Position> current_site = swarm_geometry::global_to_enu(current, pad);
  if (!current_site || !is_in_volume(*current_site)) {
    return std::nullopt;
  }
  if (telemetry.source_sample_time_usec > motion.last_sample_usec) {
    const Seconds source_gap(
      Micros(static_cast<double>(telemetry.source_sample_time_usec - motion.last_sample_usec)));
    const std::optional<Position> displacement =
      swarm_geometry::global_to_enu(current, motion.last_observation);
    // A reference reset can move ENU discontinuously while physical position stays continuous.
    if (!displacement || source_gap > Seconds(profile::maximum_position_sample_gap_sec) ||
      std::hypot((*displacement)[0], (*displacement)[1]) >
      profile::horizontal_arrival_tolerance_m +
      source_gap.count() * profile::maximum_horizontal_speed_mps ||
      std::abs((*displacement)[2]) > profile::vertical_arrival_tolerance_m +
      source_gap.count() * profile::maximum_vertical_speed_mps)
    {
      return std::nullopt;
    }
    motion.last_observation = current;
    motion.last_sample_usec = telemetry.source_sample_time_usec;
  }
  const std::optional<Position> destination = motion.target ?
    swarm_geometry::global_to_enu(*motion.target, pad) : std::nullopt;
  const Clock::time_point now = Clock::now();
  const double interval_sec = std::min(1.0 / setpoint_rate_hz_,
      Seconds(now - motion.last_setpoint).count());
  pace(motion.position_site, motion.velocity_site, destination, interval_sec);
  motion.last_setpoint = now;
  if (!is_in_volume(motion.position_site)) {
    return std::nullopt;
  }
  const std::optional<GlobalPosition> paced = enu_to_global(
    motion.position_site, pad.latitude_deg, pad.longitude_deg, pad.altitude_amsl_m);
  return paced ? project_geographic_target(*paced, telemetry) : std::nullopt;
}

bool VehicleControlNode::geographic_command_reached(const GlobalPosition & target)
{
  const std::optional<Position> target_site = swarm_geometry::global_to_enu(target, pad);
  std::lock_guard<std::mutex> lock(control_mutex_);
  return geographic_motion_ && target_site &&
         distance(geographic_motion_->position_site, *target_site) <=
         swarm_geometry::projection_tolerance_m;
}

std::optional<VehicleTelemetry> VehicleControlNode::wait_for_geographic_arrival(
  const GlobalPosition & target, const double hold_duration_sec,
  const Clock::time_point & deadline, const std::function<bool()> & is_cancelled,
  const std::function<void(double, double, const VehicleTelemetry &)> & progress,
  std::string & failure)
{
  std::uint64_t previous_sample = 0;
  std::uint64_t previous_frame = 0;
  std::uint64_t first_settled_sample = 0;
  Clock::time_point first_settled_receive{};
  Clock::time_point last_feedback{};
  const double required_dwell_sec = profile::settling_duration_sec + hold_duration_sec;
  while (Clock::now() < deadline && !is_cancelled()) {
    const VehicleTelemetry telemetry = px4_adapter_->telemetry();
    if (!has_geographic_authority(telemetry) || !telemetry.offboard || !telemetry.armed) {
      failure = "PX4 Offboard authority or coherent geographic telemetry was lost";
      return std::nullopt;
    }
    if (telemetry.source_sample_time_usec > previous_sample) {
      const GlobalPosition current = *geographic_position(telemetry);
      const std::optional<Position> error = swarm_geometry::global_to_enu(current, target);
      if (!error) {
        failure = "cannot measure geographic target error";
        return std::nullopt;
      }
      if (telemetry.local_frame_revision != previous_frame ||
        Micros(static_cast<double>(telemetry.source_sample_time_usec - previous_sample)) >
        Seconds(profile::maximum_position_sample_gap_sec))
      {
        first_settled_sample = 0;
      }
      const double horizontal_error_m = std::hypot((*error)[0], (*error)[1]);
      const bool is_arrived = !telemetry.landed && is_settled(telemetry.velocity_enu) &&
        horizontal_error_m <= profile::horizontal_arrival_tolerance_m &&
        std::abs((*error)[2]) <= profile::vertical_arrival_tolerance_m &&
        geographic_command_reached(target);
      double dwell_sec = 0.0;
      if (!is_arrived) {
        first_settled_sample = 0;
      } else if (first_settled_sample == 0U) {
        first_settled_sample = telemetry.source_sample_time_usec;
        first_settled_receive = telemetry.position_received;
      } else {
        const Seconds source_dwell(
          Micros(static_cast<double>(telemetry.source_sample_time_usec - first_settled_sample)));
        dwell_sec = std::min(source_dwell.count(),
            Seconds(telemetry.position_received - first_settled_receive).count());
        if (dwell_sec >= required_dwell_sec) {
          return telemetry;
        }
      }
      previous_sample = telemetry.source_sample_time_usec;
      previous_frame = telemetry.local_frame_revision;
      if (Clock::now() - last_feedback >= feedback_interval) {
        progress(std::hypot(horizontal_error_m, (*error)[2]),
          std::max(0.0, dwell_sec - profile::settling_duration_sec), telemetry);
        last_feedback = Clock::now();
      }
    }
    std::this_thread::sleep_for(poll_interval);
  }
  failure = is_cancelled() ? "geographic stage canceled" : "geographic arrival deadline elapsed";
  return std::nullopt;
}

void VehicleControlNode::execute_geographic_takeoff(const std::shared_ptr<TakeoffHandle> & handle)
{
  using Command = px4_msgs::msg::VehicleCommand;
  const std::shared_ptr<const Takeoff::Goal> goal = handle->get_goal();
  const std::shared_ptr<Takeoff::Result> result = std::make_shared<Takeoff::Result>();
  const GlobalPosition target = swarm_geometry::from_message(goal->geographic_target);
  const Clock::time_point deadline = deadline_after(static_cast<double>(goal->timeout_sec));
  const Clock::time_point prestream_end = Clock::now() + prestream_duration;
  const VehicleTelemetry start = px4_adapter_->telemetry();
  const std::function<bool()> is_cancelled =
    [this, handle]() {return is_stopping() || handle->is_canceling();};
  const std::function<bool()> should_stop_transition = [this, &is_cancelled]() {
      const VehicleTelemetry current = px4_adapter_->telemetry();
      return is_cancelled() || !has_geographic_authority(current) ||
             (!current.armed && !current.preflight_checks_pass);
    };
  std::string failure;
  bool ready_for_offboard = false;
  bool ready_to_arm = false;
  if (prestream_end >= deadline || start.offboard || start.armed || !start.landed ||
    !wait_for_prestream(prestream_end, should_stop_transition, failure))
  {
    failure = "guarded Offboard prestream did not complete";
  } else {
    const VehicleTelemetry ready = px4_adapter_->telemetry();
    std::lock_guard<std::mutex> lock(control_mutex_);
    ready_for_offboard = stream_requested_ && geographic_motion_ && !ready.armed &&
      ready.landed && !ready.offboard && start.navigation_state == ready.navigation_state;
    if (ready_for_offboard) {
      geographic_motion_->offboard_entry_requested = true;
    } else {
      failure = "PX4 state changed before geographic Offboard entry";
    }
  }
  if (ready_for_offboard && request_transition(
      "geographic Offboard mode", Command::VEHICLE_CMD_DO_SET_MODE,
      custom_mode_enabled, offboard_custom_mode, 0.0F,
      [&start](const VehicleTelemetry & current) {
        return current.offboard && current.status_source_time_usec > start.status_source_time_usec;
      }, should_stop_transition, failure, deadline))
  {
    const VehicleTelemetry ready = px4_adapter_->telemetry();
    std::lock_guard<std::mutex> lock(control_mutex_);
    ready_to_arm = stream_requested_ && geographic_motion_ && ready.offboard && !ready.armed;
    if (ready_to_arm) {
      stream_mode_established_ = true;
      geographic_motion_->arming_requested = true;
    } else {
      failure = "PX4 state changed before geographic arming";
    }
  }
  if (ready_to_arm && request_transition(
      "geographic arming", Command::VEHICLE_CMD_COMPONENT_ARM_DISARM,
      arm_command_value, 0.0F, 0.0F,
      [&start](const VehicleTelemetry & current) {
        return current.armed && current.offboard &&
               current.status_source_time_usec > start.status_source_time_usec;
      }, should_stop_transition, failure, deadline))
  {
    set_geographic_target(target);
    const std::optional<VehicleTelemetry> observed = wait_for_geographic_arrival(
      target, 0.0, deadline, is_cancelled,
      [this, &handle, &target](const double, const double, const VehicleTelemetry & telemetry) {
        const GlobalPosition current = *geographic_position(telemetry);
        const std::shared_ptr<Takeoff::Feedback> feedback = std::make_shared<Takeoff::Feedback>();
        feedback->current_altitude_m = static_cast<float>(current.altitude_amsl_m);
        feedback->target_altitude_m = static_cast<float>(target.altitude_amsl_m);
        handle->publish_feedback(feedback);
      }, failure);
    if (observed) {
      result->final_state = make_state(*observed);
      result->geographic_completion_valid = result->final_state.global_position_valid;
      result->success = result->geographic_completion_valid;
    }
  }
  if (!result->success) {
    brake_geographic_motion();
  }
  result->message = result->success ? "Geographic takeoff position settled" :
    (failure.empty() ? "Geographic takeoff evidence expired" : failure);
  finish_goal();
  report(handle, result);
}

void VehicleControlNode::execute_geographic_navigation(const std::shared_ptr<NavigateHandle> & handle)
{
  const std::shared_ptr<const NavigateTo::Goal> goal = handle->get_goal();
  const std::shared_ptr<NavigateTo::Result> result = std::make_shared<NavigateTo::Result>();
  const GlobalPosition target = swarm_geometry::from_message(goal->geographic_target);
  const Clock::time_point deadline = deadline_after(static_cast<double>(goal->timeout_sec));
  result->final_distance_m = std::numeric_limits<float>::quiet_NaN();
  result->final_yaw_error_rad = std::numeric_limits<float>::quiet_NaN();
  if (!handle->is_canceling() && !is_stopping()) {
    set_geographic_target(target);
  }
  std::string failure;
  const std::optional<VehicleTelemetry> observed = wait_for_geographic_arrival(
    target, 0.0, deadline, [this, &handle]() {return is_stopping() || handle->is_canceling();},
    [&handle](const double error_m, const double, const VehicleTelemetry &) {
      const std::shared_ptr<NavigateTo::Feedback> feedback =
        std::make_shared<NavigateTo::Feedback>();
      feedback->distance_to_target_m = static_cast<float>(error_m);
      handle->publish_feedback(feedback);
    }, failure);
  if (observed) {
    result->final_state = make_state(*observed);
    result->geographic_completion_valid = result->final_state.global_position_valid;
    result->success = result->geographic_completion_valid;
    const std::optional<Position> error =
      swarm_geometry::global_to_enu(*geographic_position(*observed), target);
    if (error) {
      result->final_distance_m = static_cast<float>(distance(*error, Position{}));
    }
  }
  if (!result->success) {
    brake_geographic_motion();
  }
  result->message = result->success ? "Geographic waypoint position settled" :
    (failure.empty() ? "Geographic waypoint evidence expired" : failure);
  finish_goal();
  report(handle, result);
}

void VehicleControlNode::execute_geographic_hold(const std::shared_ptr<HoldHandle> & handle)
{
  const std::shared_ptr<const HoldGeographic::Goal> goal = handle->get_goal();
  const std::shared_ptr<HoldGeographic::Result> result = std::make_shared<HoldGeographic::Result>();
  const GlobalPosition target = swarm_geometry::from_message(goal->geographic_target);
  const Clock::time_point deadline = deadline_after(static_cast<double>(goal->timeout_sec));
  if (!handle->is_canceling() && !is_stopping()) {
    set_geographic_target(target);
  }
  std::string failure;
  const std::optional<VehicleTelemetry> observed = wait_for_geographic_arrival(
    target, static_cast<double>(goal->duration_sec), deadline,
    [this, &handle]() {return is_stopping() || handle->is_canceling();},
    [&handle](const double, const double dwell_sec, const VehicleTelemetry &) {
      const std::shared_ptr<HoldGeographic::Feedback> feedback =
        std::make_shared<HoldGeographic::Feedback>();
      feedback->settled_duration_sec = static_cast<float>(dwell_sec);
      handle->publish_feedback(feedback);
    }, failure);
  if (observed) {
    result->final_state = make_state(*observed);
    result->geographic_completion_valid = result->final_state.global_position_valid;
    result->success = result->geographic_completion_valid;
  }
  if (!result->success) {
    brake_geographic_motion();
  }
  result->message = result->success ? "Geographic hold duration confirmed" :
    (failure.empty() ? "Geographic hold evidence expired" : failure);
  finish_goal();
  report(handle, result);
}

void VehicleControlNode::execute_geographic_land(const std::shared_ptr<LandHandle> & handle)
{
  using Command = px4_msgs::msg::VehicleCommand;
  const std::shared_ptr<const Land::Goal> goal = handle->get_goal();
  const std::shared_ptr<Land::Result> result = std::make_shared<Land::Result>();
  const GlobalPosition target = swarm_geometry::from_message(goal->geographic_target);
  const Clock::time_point deadline = deadline_after(static_cast<double>(goal->timeout_sec));
  const VehicleTelemetry start = px4_adapter_->telemetry();
  std::optional<std::uint64_t> generation;
  {
    std::lock_guard<std::mutex> lock(control_mutex_);
    if (!handle->is_canceling() && !is_stopping() && start.source_epoch == reserved_source_epoch_ &&
      can_reserve_geographic(GoalKind::Land, target, start))
    {
      landing_command_started_ = true;
      generation = px4_adapter_->publish_land_command(get_clock()->now().nanoseconds() / 1000);
    }
  }
  const std::function<bool()> is_cancelled =
    [this, &handle]() {return is_stopping() || handle->is_canceling();};
  std::string failure = "guarded landing approach is unavailable";
  if (generation && wait_for_command_acknowledgement(
      Command::VEHICLE_CMD_NAV_LAND, *generation,
      std::min(deadline, deadline_after(command_ack_timeout_sec_)), is_cancelled, failure))
  {
    bool confirmed_auto_land = false;
    bool requested_disarmed_hold = false;
    failure = "guarded landing deadline elapsed before touchdown confirmation";
    while (Clock::now() < deadline && !is_cancelled()) {
      const VehicleTelemetry current = px4_adapter_->telemetry();
      if (!has_fresh_geographic_state(current) || current.source_epoch != start.source_epoch ||
        current.failsafe)
      {
        failure = "landing telemetry became stale or PX4 changed authority";
        break;
      }
      const std::optional<Position> touchdown =
        swarm_geometry::global_to_enu(*geographic_position(current), target);
      if (!touchdown || std::hypot((*touchdown)[0], (*touchdown)[1]) >
        profile::touchdown_radius_m)
      {
        failure = "vehicle left the guarded touchdown area";
        break;
      }
      if (current.status_source_time_usec > start.status_source_time_usec) {
        confirmed_auto_land = confirmed_auto_land ||
          current.navigation_state == Status::NAVIGATION_STATE_AUTO_LAND;
      }
      if (confirmed_auto_land && current.landed && !current.armed &&
        current.land_source_time_usec > start.land_source_time_usec &&
        current.status_source_time_usec > start.status_source_time_usec &&
        current.source_sample_time_usec > start.source_sample_time_usec &&
        std::abs((*touchdown)[2]) <= profile::maximum_ground_altitude_error_m &&
        is_settled(current.velocity_enu))
      {
        if (!current.offboard) {
          result->final_state = make_state(current);
          result->geographic_completion_valid = result->final_state.global_position_valid;
          result->landed = result->geographic_completion_valid;
          result->success = result->landed;
          break;
        }
        // PX4 can restore the previous mode on disarm after Auto Land.
        if (!requested_disarmed_hold) {
          const std::uint64_t hold_generation = px4_adapter_->publish_vehicle_command(
            Command::VEHICLE_CMD_DO_SET_MODE, custom_mode_enabled, auto_custom_mode,
            auto_loiter_sub_mode, get_clock()->now().nanoseconds() / 1000);
          if (!wait_for_command_acknowledgement(
              Command::VEHICLE_CMD_DO_SET_MODE, hold_generation,
              std::min(deadline, deadline_after(command_ack_timeout_sec_)), is_cancelled, failure))
          {
            break;
          }
          requested_disarmed_hold = true;
          failure = "PX4 retained Offboard after confirmed touchdown and disarm";
        }
      }
      if (!current.offboard && current.navigation_state != Status::NAVIGATION_STATE_AUTO_LAND &&
        !current.landed)
      {
        failure = "PX4 withdrew landing authority before touchdown";
        break;
      }
      std::this_thread::sleep_for(poll_interval);
    }
  }
  result->message = result->success ? "PX4 confirmed guarded touchdown and disarm" : failure;
  finish_goal();
  report(handle, result);
}

}  // namespace vehicle_control
