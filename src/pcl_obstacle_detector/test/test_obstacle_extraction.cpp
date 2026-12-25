#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "pcl_obstacle_detector/obstacle_extraction.hpp"

using pcl_obstacle_detector::Cloud;
using pcl_obstacle_detector::extractObstacles;

namespace
{

constexpr float kFloorY = 0.15F;  // The camera is 15 cm above the floor, y points down.

void addFloor(Cloud & cloud)
{
  for (float x = -1.0F; x < 1.5F; x += 0.01F) {
    for (float z = 0.3F; z < 6.0F; z += 0.01F) {
      cloud.push_back({x, kFloorY, z});
    }
  }
}

/// The half of an upright barrel that a camera at the origin can see.
void addBarrel(Cloud & cloud, float x, float z, float radius = 0.1F, float height = 0.3F)
{
  for (float angle = 0.0F; angle < static_cast<float>(M_PI); angle += 0.05F) {
    for (float up = 0.02F; up < height; up += 0.006F) {
      cloud.push_back({x + radius * std::cos(angle), kFloorY - up, z - radius * std::sin(angle)});
    }
  }
}

}  // namespace

TEST(ExtractObstacles, FindsEveryBarrelAndIgnoresTheFloor)
{
  auto cloud = pcl::make_shared<Cloud>();
  addFloor(*cloud);
  addBarrel(*cloud, -0.5F, 1.0F);
  addBarrel(*cloud, 0.4F, 1.5F);

  auto obstacles = extractObstacles(cloud);

  ASSERT_EQ(obstacles.size(), 2U);
  if (obstacles[0].center.x() > obstacles[1].center.x()) {
    std::swap(obstacles[0], obstacles[1]);
  }
  EXPECT_NEAR(obstacles[0].center.x(), -0.5F, 0.02F);
  EXPECT_NEAR(obstacles[1].center.x(), 0.4F, 0.02F);
  EXPECT_NEAR(obstacles[1].center.z(), 1.5F, 0.1F);
  EXPECT_NEAR(obstacles[1].size.x(), 0.2F, 0.02F);
  EXPECT_NEAR(obstacles[1].size.y(), 0.3F, 0.04F);
}

TEST(ExtractObstacles, IgnoresBarrelsBeyondTheMaximumDepth)
{
  auto cloud = pcl::make_shared<Cloud>();
  addFloor(*cloud);
  addBarrel(*cloud, 0.0F, 2.5F);

  EXPECT_TRUE(extractObstacles(cloud).empty());
}

TEST(ExtractObstacles, KeepsAWallLargerThanTheVisibleFloor)
{
  auto cloud = pcl::make_shared<Cloud>();
  for (float x = -0.4F; x < 0.4F; x += 0.005F) {
    for (float z = 0.8F; z < 1.0F; z += 0.005F) {
      cloud->push_back({x, kFloorY, z});
    }
    for (float up = 0.02F; up < 0.6F; up += 0.005F) {
      cloud->push_back({x, kFloorY - up, 1.0F});
    }
  }

  const auto obstacles = extractObstacles(cloud);

  ASSERT_EQ(obstacles.size(), 1U);
  EXPECT_NEAR(obstacles[0].center.z(), 1.0F, 0.02F);
  EXPECT_NEAR(obstacles[0].size.x(), 0.8F, 0.02F);
}

TEST(ExtractObstacles, FindsABarrelWhenNoFloorIsVisible)
{
  auto cloud = pcl::make_shared<Cloud>();
  addBarrel(*cloud, 0.0F, 1.0F);

  EXPECT_FALSE(extractObstacles(cloud).empty());
}

TEST(ExtractObstacles, HandlesCloudsWithoutValidPoints)
{
  auto cloud = pcl::make_shared<Cloud>();
  EXPECT_TRUE(extractObstacles(cloud).empty());

  constexpr float nan = std::numeric_limits<float>::quiet_NaN();
  cloud->push_back({nan, nan, nan});
  EXPECT_TRUE(extractObstacles(cloud).empty());
}
