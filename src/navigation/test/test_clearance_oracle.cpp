#include <gtest/gtest.h>

#include <limits>
#include <numbers>

#include <navigation/clearance_oracle.hpp>
#include <navigation/footprint_collision.hpp>

namespace
{
constexpr double kRadius = 0.5656854249;

TEST(ClearanceOracle, FlatCorridorRejectsBelowCircumscribedDiameter)
{
  // Half of a 1.0 m corridor is inside R=0.566: either wall blocks its centreline.
  EXPECT_TRUE(navigation::footprintBlocksObstacle(
    Eigen::Vector2d(0.0, 0.50), 0, Eigen::Vector2d::Zero(), kRadius, 0.4, 0.4));
}

TEST(ClearanceOracle, FlatCorridorAcceptsAboveCircumscribedDiameter)
{
  // A 1.20 m corridor leaves 0.60 m to either wall.
  EXPECT_FALSE(navigation::footprintBlocksObstacle(
    Eigen::Vector2d(0.0, 0.60), 0, Eigen::Vector2d::Zero(), kRadius, 0.4, 0.4));
}

TEST(ClearanceOracle, DirectionalTerrainUsesAlignedSquare)
{
  const uint8_t slope = static_cast<uint8_t>(
    navigation::terrain_core::TerrainType::SLOPE);
  EXPECT_FALSE(navigation::footprintBlocksObstacle(
    Eigen::Vector2d(0.0, 0.50), slope, Eigen::Vector2d::UnitX(), kRadius, 0.4, 0.4));
  EXPECT_TRUE(navigation::footprintBlocksObstacle(
    Eigen::Vector2d(0.0, 0.39), slope, Eigen::Vector2d::UnitX(), kRadius, 0.4, 0.4));
}

TEST(FootprintCollision, RotationSweepsCornerOutsideSearchRadius)
{
  cv::Mat1b free(101, 101, uint8_t{255});
  free(50, 63) = 0;  // Obstacle centre at (0.39, 0).
  navigation::FootprintCollision body(free, {-1.515, -1.515}, .03, .30, .30);
  const Eigen::Vector2d p = Eigen::Vector2d::Zero();
  EXPECT_TRUE(body.clear(p, 0.));
  EXPECT_TRUE(body.clear(p, std::numbers::pi / 2.));
  EXPECT_FALSE(body.clear(p, std::numbers::pi / 4.));
  EXPECT_FALSE(body.sweep(p, 0., p, std::numbers::pi / 2.));
  EXPECT_TRUE(body.sweep(p, 3.13, p, -3.13));
}

TEST(FootprintCollision, WholeCellsAndIntermediatePositions)
{
  cv::Mat1b free(101, 101, uint8_t{255});
  free(50, 50) = 0;
  navigation::FootprintCollision body(free, {-1.515, -1.515}, .03, .30, .30);
  EXPECT_FALSE(body.clear({.31, 0.}, 0.));
  EXPECT_TRUE(body.clear({.32, 0.}, 0.));
  EXPECT_FALSE(body.sweep({-.6, 0.}, 0., {.6, 0.}, 0.));
  EXPECT_TRUE(body.sweep({-.6, .33}, 0., {.6, .33}, 0.));
  EXPECT_FALSE(body.clear({1.22, 0.}, 0.));
  EXPECT_FALSE(body.sweep({0., .6}, 0., {std::numeric_limits<double>::quiet_NaN(), 0.}, 0.));
}
}  // namespace
