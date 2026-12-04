#include <cmath>
#include <optional>

#include <gtest/gtest.h>

#include "swarm_geometry/geography.hpp"
#include "swarm_geometry/site_profile.hpp"

namespace
{
using swarm_geometry::GlobalPosition;
using swarm_geometry::Position;

TEST(Geography, SoloNorthLeg)
{
  const GlobalPosition pad{
    swarm_geometry::solo_site::pad_latitude_deg,
    swarm_geometry::solo_site::pad_longitude_deg,
    swarm_geometry::solo_site::pad_altitude_amsl_m};
  const GlobalPosition target{47.398010, 8.546000, 3.0};
  const std::optional<Position> offset = swarm_geometry::global_to_enu(target, pad);
  ASSERT_TRUE(offset.has_value());
  EXPECT_NEAR((*offset)[0], 0.0, 0.001);
  EXPECT_NEAR((*offset)[1], 6.671696, 0.001);
  EXPECT_DOUBLE_EQ((*offset)[2], 3.0);
  const std::optional<GlobalPosition> restored = swarm_geometry::enu_to_global(
    *offset, pad.latitude_deg, pad.longitude_deg, pad.altitude_amsl_m);
  ASSERT_TRUE(restored.has_value());
  EXPECT_NEAR(restored->latitude_deg, target.latitude_deg, 1e-10);
  EXPECT_NEAR(restored->longitude_deg, target.longitude_deg, 1e-10);
  EXPECT_DOUBLE_EQ(restored->altitude_amsl_m, target.altitude_amsl_m);
}

TEST(Geography, LongitudeWrapAndAntipode)
{
  const GlobalPosition reference{0.0, 179.999, 1.0};
  const std::optional<Position> offset =
    swarm_geometry::global_to_enu({0.0, -179.999, 1.0}, reference);
  ASSERT_TRUE(offset.has_value());
  EXPECT_NEAR((*offset)[0], 222.389853, 0.001);
  EXPECT_FALSE(swarm_geometry::global_to_enu({0.0, -0.001, 1.0}, reference).has_value());
}
}  // namespace
