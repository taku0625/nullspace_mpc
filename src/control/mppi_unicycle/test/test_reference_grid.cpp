#include "reference_grid.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace mppi_unicycle
{
namespace
{
TEST(ReferenceGrid, InterpolatesDistanceAndReadsTheNearestYawAcrossTheAngleBoundary)
{
  grid_map::GridMap map({distance_layer, yaw_layer});
  map.setGeometry({2.0, 2.0}, 0.5);
  for (int row = 0; row < map.getSize()(0); ++row) {
    for (int column = 0; column < map.getSize()(1); ++column) {
      const grid_map::Index index(row, column);
      grid_map::Position position;
      ASSERT_TRUE(map.getPosition(index, position));
      map.at(distance_layer, index) = position.x() < 0.0 ? 0.1F : 0.5F;
      map.at(yaw_layer, index) = position.x() < 0.0 ? 3.12F : -3.12F;
    }
  }
  const auto left = reference_at(map, {-0.01, 0.0}, 0.6);
  const auto right = reference_at(map, {0.01, 0.0}, 0.6);
  ASSERT_TRUE(left.distance && left.ref_yaw && right.distance && right.ref_yaw);
  EXPECT_NEAR(*left.distance, 0.292, 1e-6);
  EXPECT_NEAR(*right.distance, 0.308, 1e-6);
  EXPECT_NEAR(*left.ref_yaw, 3.12, 1e-6);
  EXPECT_NEAR(*right.ref_yaw, -3.12, 1e-6);
}

TEST(ReferenceGrid, KeepsTheDistanceCostWhenTheReferenceDirectionIsUndefined)
{
  grid_map::GridMap map;
  map.setGeometry({1.0, 1.0}, 0.1);
  map.add(distance_layer, 0.6F);
  map.add(yaw_layer, std::numeric_limits<float>::quiet_NaN());
  for (const grid_map::Position position : {grid_map::Position(0.0, 0.0),
      grid_map::Position(2.0, 0.0)})
  {
    const auto cost = reference_at(map, position, 0.6);
    ASSERT_TRUE(cost.distance && cost.ref_yaw);
    EXPECT_NEAR(*cost.distance, 0.6, 1e-6);
    EXPECT_FALSE(std::isfinite(*cost.ref_yaw));
  }
}
}  // namespace
}  // namespace mppi_unicycle
