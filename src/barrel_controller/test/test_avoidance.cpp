#include <gtest/gtest.h>

#include "barrel_controller/avoidance.hpp"

using barrel_controller::avoidBarrels;

TEST(AvoidBarrels, DrivesStraightOnAFreeRoad)
{
  const auto velocity = avoidBarrels({});
  EXPECT_DOUBLE_EQ(velocity.linear, 0.17);
  EXPECT_DOUBLE_EQ(velocity.angular, 0.0);
}

TEST(AvoidBarrels, SlowsDownAndTurnsAwayFromTheBarrel)
{
  const auto barrel_left = avoidBarrels({{0.4, 0.3}});
  EXPECT_DOUBLE_EQ(barrel_left.linear, 0.6 * 0.17);
  EXPECT_DOUBLE_EQ(barrel_left.angular, -0.3);

  EXPECT_DOUBLE_EQ(avoidBarrels({{0.4, -0.3}}).angular, 0.3);
}

TEST(AvoidBarrels, ReactsToTheClosestBarrel)
{
  EXPECT_DOUBLE_EQ(avoidBarrels({{0.6, 0.3}, {0.3, -0.3}}).angular, 0.3);
}

TEST(AvoidBarrels, IgnoresBarrelsBehindOrFarAway)
{
  EXPECT_DOUBLE_EQ(avoidBarrels({{-0.2, 0.2}, {0.7, 0.2}}).angular, 0.0);
}
