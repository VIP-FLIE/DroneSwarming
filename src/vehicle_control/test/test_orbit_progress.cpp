// Copyright 2026 DroneSwarming maintainers.
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "vehicle_control/orbit_progress.hpp"

namespace vehicle_control
{
namespace
{

constexpr double pi = 3.14159265358979323846;
constexpr double radius_m = 5.0;
constexpr double altitude_m = 4.0;
constexpr double radial_tolerance_m = 0.5;
constexpr double altitude_tolerance_m = 0.5;
constexpr double maximum_speed_mps = 3.0;
constexpr std::uint64_t interval_us = 200'000;
constexpr double angular_step_rad = 0.1;

OrbitProgress make_progress(const bool clockwise = false, const double speed_mps = maximum_speed_mps)
{
  return {{0.0, 0.0, altitude_m}, radius_m, clockwise, radial_tolerance_m,
    altitude_tolerance_m, speed_mps};
}

Position position_at_angle(const double angle_rad)
{
  return {radius_m * std::cos(angle_rad), radius_m * std::sin(angle_rad), altitude_m};
}

}  // namespace

TEST(OrbitProgress, CountsClockwiseAcrossAngleWrap)
{
  OrbitProgress progress = make_progress(true);
  progress.update(position_at_angle(-pi + angular_step_rad / 2.0), interval_us);
  const std::optional<OrbitProgressSample> sample = progress.update(
    position_at_angle(pi - angular_step_rad / 2.0), 2U * interval_us);

  ASSERT_TRUE(sample);
  EXPECT_TRUE(sample->in_orbit_band);
  EXPECT_NEAR(angular_step_rad, sample->angular_step_rad, 1.0e-9);
  EXPECT_NEAR(angular_step_rad / (2.0 * pi), sample->completed_revolutions, 1.0e-9);
}

TEST(OrbitProgress, CountsCounterclockwiseAcrossAngleWrap)
{
  OrbitProgress progress = make_progress();
  progress.update(position_at_angle(pi - angular_step_rad / 2.0), interval_us);
  const std::optional<OrbitProgressSample> sample = progress.update(
    position_at_angle(-pi + angular_step_rad / 2.0), 2U * interval_us);

  ASSERT_TRUE(sample);
  EXPECT_TRUE(sample->in_orbit_band);
  EXPECT_NEAR(angular_step_rad, sample->angular_step_rad, 1.0e-9);
  EXPECT_NEAR(angular_step_rad / (2.0 * pi), sample->completed_revolutions, 1.0e-9);
}

TEST(OrbitProgress, ReversalAndWrapJitterSubtractFromNetProgress)
{
  OrbitProgress progress = make_progress();
  const Position before_wrap = position_at_angle(pi - angular_step_rad / 2.0);
  const Position after_wrap = position_at_angle(-pi + angular_step_rad / 2.0);
  progress.update(before_wrap, interval_us);
  progress.update(after_wrap, 2U * interval_us);
  const std::optional<OrbitProgressSample> sample = progress.update(before_wrap, 3U * interval_us);

  ASSERT_TRUE(sample);
  EXPECT_NEAR(-angular_step_rad, sample->angular_step_rad, 1.0e-9);
  EXPECT_DOUBLE_EQ(0.0, sample->completed_revolutions);
}

TEST(OrbitProgress, RebaselinesAfterLeavingOrbitBand)
{
  OrbitProgress progress = make_progress();
  progress.update(position_at_angle(0.0), interval_us);
  progress.update(position_at_angle(angular_step_rad), 2U * interval_us);
  const std::optional<OrbitProgressSample> outside_band = progress.update(
    {0.0, 0.0, altitude_m}, 3U * interval_us);
  ASSERT_TRUE(outside_band);
  EXPECT_FALSE(outside_band->in_orbit_band);

  const std::optional<OrbitProgressSample> baseline_sample = progress.update(
    position_at_angle(pi), 4U * interval_us);
  ASSERT_TRUE(baseline_sample);
  EXPECT_DOUBLE_EQ(0.0, baseline_sample->angular_step_rad);
  const std::optional<OrbitProgressSample> next_sample = progress.update(
    position_at_angle(pi + angular_step_rad), 5U * interval_us);
  ASSERT_TRUE(next_sample);
  EXPECT_NEAR(angular_step_rad, next_sample->angular_step_rad, 1.0e-9);
  EXPECT_NEAR(angular_step_rad / pi, next_sample->completed_revolutions, 1.0e-9);
}

TEST(OrbitProgress, RequiresBothRadiusAndAltitudeToBeInBand)
{
  OrbitProgress progress = make_progress();
  const std::optional<OrbitProgressSample> sample = progress.update(
    {radius_m, 0.0, altitude_m + 2.0 * altitude_tolerance_m}, interval_us);

  ASSERT_TRUE(sample);
  EXPECT_FALSE(sample->in_orbit_band);
  EXPECT_DOUBLE_EQ(0.0, sample->completed_revolutions);
}

TEST(OrbitProgress, RejectsDuplicateAndOlderTimestampsWithoutChangingBaseline)
{
  OrbitProgress progress = make_progress();
  progress.update(position_at_angle(0.0), interval_us);
  EXPECT_FALSE(progress.update(position_at_angle(pi), interval_us));
  EXPECT_FALSE(progress.update(position_at_angle(-pi / 2.0), interval_us - 1U));
  const std::optional<OrbitProgressSample> sample = progress.update(
    position_at_angle(angular_step_rad), 2U * interval_us);

  ASSERT_TRUE(sample);
  EXPECT_NEAR(angular_step_rad, sample->angular_step_rad, 1.0e-9);
}

TEST(OrbitProgress, UnknownTimestampAndLongGapBreakContinuity)
{
  OrbitProgress progress = make_progress();
  progress.update(position_at_angle(0.0), interval_us);
  EXPECT_FALSE(progress.update(position_at_angle(angular_step_rad), 0U));
  const std::optional<OrbitProgressSample> after_unknown = progress.update(
    position_at_angle(angular_step_rad), 2U * interval_us);
  ASSERT_TRUE(after_unknown);
  EXPECT_DOUBLE_EQ(0.0, after_unknown->angular_step_rad);

  const std::optional<OrbitProgressSample> after_gap = progress.update(
    position_at_angle(pi), 4U * interval_us);
  ASSERT_TRUE(after_gap);
  EXPECT_FALSE(after_gap->is_discontinuous);
  EXPECT_DOUBLE_EQ(0.0, after_gap->angular_step_rad);
  const std::optional<OrbitProgressSample> after_gap_baseline = progress.update(
    position_at_angle(pi + angular_step_rad), 5U * interval_us);
  ASSERT_TRUE(after_gap_baseline);
  EXPECT_NEAR(angular_step_rad, after_gap_baseline->angular_step_rad, 1.0e-9);
}

TEST(OrbitProgress, RejectsSpatialJumpWithAdvancingTimestampBeforeCreditingProgress)
{
  OrbitProgress progress = make_progress();
  progress.update(position_at_angle(0.0), interval_us);
  const std::optional<OrbitProgressSample> measured = progress.update(
    position_at_angle(angular_step_rad), 2U * interval_us);
  ASSERT_TRUE(measured);
  const std::optional<OrbitProgressSample> jump = progress.update(
    position_at_angle(angular_step_rad + pi / 4.0), 3U * interval_us);
  ASSERT_TRUE(jump);
  EXPECT_TRUE(jump->in_orbit_band);
  EXPECT_TRUE(jump->is_discontinuous);
  EXPECT_GT(jump->displacement_m, jump->maximum_displacement_m);
  EXPECT_DOUBLE_EQ(0.0, jump->angular_step_rad);
  EXPECT_DOUBLE_EQ(measured->completed_revolutions, jump->completed_revolutions);
  const std::optional<OrbitProgressSample> after_jump = progress.update(
    position_at_angle(pi), 4U * interval_us);
  ASSERT_TRUE(after_jump);
  EXPECT_DOUBLE_EQ(measured->completed_revolutions, after_jump->completed_revolutions);
}

TEST(OrbitProgress, ShortSampleIntervalRestrictsDisplacement)
{
  OrbitProgress progress = make_progress();
  progress.update(position_at_angle(0.0), interval_us);
  const std::optional<OrbitProgressSample> sample = progress.update(
    position_at_angle(angular_step_rad), interval_us + 1U);

  ASSERT_TRUE(sample);
  EXPECT_TRUE(sample->is_discontinuous);
  EXPECT_DOUBLE_EQ(0.0, sample->completed_revolutions);
}

TEST(OrbitProgress, ChecksVerticalDisplacementInsideBand)
{
  OrbitProgress progress = make_progress();
  progress.update({radius_m, 0.0, altitude_m - altitude_tolerance_m}, interval_us);
  const std::optional<OrbitProgressSample> sample = progress.update(
    {radius_m, 0.0, altitude_m + altitude_tolerance_m}, 2U * interval_us);
  ASSERT_TRUE(sample);
  EXPECT_TRUE(sample->in_orbit_band);
  EXPECT_TRUE(sample->is_discontinuous);
}

TEST(OrbitProgress, RetainsAngularLimitWhenSpeedWouldPermitLargerDisplacement)
{
  constexpr double high_speed_mps = 50.0;
  OrbitProgress progress = make_progress(false, high_speed_mps);
  progress.update(position_at_angle(0.0), interval_us);
  const std::optional<OrbitProgressSample> sample = progress.update(
    position_at_angle(pi), 2U * interval_us);
  ASSERT_TRUE(sample);
  EXPECT_LT(sample->displacement_m, sample->maximum_displacement_m);
  EXPECT_TRUE(sample->is_discontinuous);
}

TEST(OrbitProgress, CountsCompleteRevolutionFromOrderedSamples)
{
  OrbitProgress progress = make_progress();
  constexpr std::uint64_t steps_per_revolution = 64;
  for (std::uint64_t index = 0; index <= steps_per_revolution; ++index) {
    const double angle_rad = 2.0 * pi * static_cast<double>(index) /
      static_cast<double>(steps_per_revolution);
    const std::optional<OrbitProgressSample> sample = progress.update(
      position_at_angle(angle_rad), (index + 1U) * interval_us);
    ASSERT_TRUE(sample);
    EXPECT_FALSE(sample->is_discontinuous);
    EXPECT_NEAR(angle_rad / (2.0 * pi), sample->completed_revolutions, 1.0e-9);
  }
}

}  // namespace vehicle_control
