#include "collision_grid.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

namespace mppi_unicycle
{
namespace
{
// A costmap of 8 by 4 cells of 0.05 m around the origin. Every column along x holds one value.
grid_map::GridMap columns(const std::vector<float> & values)
{
  grid_map::GridMap map({collision_layer});
  map.setGeometry(grid_map::Length(0.05 * values.size(), 0.2), 0.05, grid_map::Position(0.0, 0.0));
  for (std::size_t column = 0; column < values.size(); ++column) {
    for (int row = 0; row < 4; ++row) {
      grid_map::Index index;
      EXPECT_TRUE(
        map.getIndex(
          {0.05 * (column + 0.5) - 0.025 * values.size(), 0.05 * (row + 0.5) - 0.1}, index));
      map.at(collision_layer, index) = values[column];
    }
  }
  return map;
}

TEST(CollisionGrid, ReadsTheCostAndTheDepthInAMarginOfACell)
{
  const float unknown = std::numeric_limits<float>::quiet_NaN();
  // Free, graded, the cells of a margin towards an obstacle, the obstacle and an unknown cell.
  auto map = columns({0.0F, 40.0F, 98.0F, 101.0F, 114.0F, 127.0F, 100.0F, unknown});
  add_margin_depth(map);
  const auto at = [&](double x, double y = 0.01) {return collision_at(map, {x, y});};

  EXPECT_EQ(at(-0.175).collision, 0.0);
  EXPECT_NEAR(at(-0.125).collision, 0.40, 1e-6);
  EXPECT_NEAR(at(-0.075).collision, 0.98, 1e-6);
  // A cell with a cost has no depth, up to its border with the cell at the edge of a margin.
  for (const double x : {-0.175, -0.125, -0.075, -0.051}) {
    EXPECT_TRUE(std::isfinite(at(x).collision));
    EXPECT_EQ(at(x).margin, 0.0);
  }

  // The robot must not be on a cell of a margin, and the cell tells how deep it lies in it.
  for (const double x : {-0.025, 0.025, 0.075}) {
    EXPECT_FALSE(std::isfinite(at(x).collision));
  }
  EXPECT_NEAR(at(-0.025).margin, 1.0 / 27.0, 1e-6);
  EXPECT_NEAR(at(0.025).margin, 14.0 / 27.0, 1e-6);
  EXPECT_NEAR(at(0.075).margin, 1.0, 1e-6);
  // Between the cells the depth changes gradually, to the sides as well.
  EXPECT_NEAR(at(-0.001).margin, (1.0 + 0.48 * 13.0) / 27.0, 1e-6);
  EXPECT_NEAR(at(0.001).margin, (1.0 + 0.52 * 13.0) / 27.0, 1e-6);
  EXPECT_NEAR(at(0.001, -0.06).margin, at(0.001, 0.03).margin, 1e-6);
  double last = 0.0;
  for (double x = -0.049; x < 0.1; x += 0.004) {
    const double depth = at(x).margin;
    EXPECT_GT(depth, 0.0);
    EXPECT_LE(depth, 1.0);
    EXPECT_GE(depth, last - 1e-9);
    last = depth;
  }
  // Towards the cells with a cost the depth falls to the one at the edge of a margin.
  EXPECT_NEAR(at(-0.049).margin, margin_edge, 1e-3);

  // A cell of an obstacle, an unknown cell and everything outside the grid have no depth: the
  // robot must not be there at all.
  for (const double x : {0.125, 0.175, 0.5, -0.5}) {
    EXPECT_FALSE(std::isfinite(at(x).collision));
    EXPECT_EQ(at(x).margin, 0.0);
  }
  EXPECT_FALSE(std::isfinite(at(0.0, 0.5).collision));
}

TEST(CollisionGrid, ContinuesADeepMarginIntoTheCellBesideIt)
{
  // A cell deep in a margin beside one with a cost, as a margin narrower than a cell leaves it.
  auto map = columns({0.0F, 0.0F, 50.0F, 114.0F, 100.0F, 100.0F});
  add_margin_depth(map);
  const auto at = [&](double x) {return collision_at(map, {x, 0.01});};
  // The cells lie at -0.125, -0.075, -0.025, 0.025, 0.075 and 0.125 m. The depth falls from
  // the cell of the margin to the middle of the cell beside it.
  EXPECT_NEAR(at(0.025).margin, 14.0 / 27.0, 1e-6);
  EXPECT_NEAR(at(0.001).margin, 0.52 * 14.0 / 27.0, 1e-6);
  EXPECT_NEAR(at(-0.001).margin, 0.48 * 14.0 / 27.0, 1e-6);
  EXPECT_NEAR(at(-0.020).margin, 0.1 * 14.0 / 27.0, 1e-6);
  EXPECT_FALSE(std::isfinite(at(-0.020).collision));
  EXPECT_EQ(at(-0.0245).margin, 0.0);
  EXPECT_NEAR(at(-0.0245).collision, 0.50, 1e-6);
  EXPECT_NEAR(at(-0.04).collision, 0.50, 1e-6);
  EXPECT_EQ(at(-0.075).collision, 0.0);
  // Towards the obstacle the depth rises to the full one.
  EXPECT_NEAR(at(0.049).margin, (14.0 + 0.48 * 13.0) / 27.0, 1e-6);
  EXPECT_EQ(at(0.051).margin, 0.0);
  EXPECT_FALSE(std::isfinite(at(0.051).collision));
}

TEST(CollisionGrid, TakesOtherCostsForObstaclesAndFindsNoMarginWithoutItsCells)
{
  // The inscribed cost of a costmap of Nav2 and values that no costmap defines.
  auto map = columns({99.0F, -2.0F, 128.0F, 100.5F, 127.0F, 0.0F});
  // Without the layer of the depth a cell of a margin is one of an obstacle.
  EXPECT_FALSE(std::isfinite(collision_at(map, {0.075, 0.0}).collision));
  EXPECT_EQ(collision_at(map, {0.075, 0.0}).margin, 0.0);

  add_margin_depth(map);
  for (const double x : {-0.125, -0.075, -0.025}) {
    EXPECT_FALSE(std::isfinite(collision_at(map, {x, 0.01}).collision));
    EXPECT_EQ(collision_at(map, {x, 0.01}).margin, 0.0);
  }
  EXPECT_NEAR(collision_at(map, {0.075, 0.01}).margin, 1.0, 1e-6);
  // At the border of the grid the cells beyond it count like the one at the border.
  EXPECT_EQ(collision_at(map, {0.125, 0.01}).collision, 0.0);
  EXPECT_EQ(collision_at(map, {0.149, 0.099}).collision, 0.0);
  EXPECT_NEAR(collision_at(map, {0.075, 0.099}).margin, 1.0, 1e-6);
  EXPECT_NEAR(collision_at(map, {0.075, -0.099}).margin, 1.0, 1e-6);
  EXPECT_FALSE(std::isfinite(collision_at(map, {-0.149, -0.099}).collision));

  // A costmap that only tells obstacles from cost has no margin, beside an obstacle either.
  auto plain = columns({0.0F, 60.0F, 100.0F, 99.0F, 30.0F, 0.0F});
  add_margin_depth(plain);
  for (const double x : {-0.149, -0.101, -0.051, 0.051, 0.099, 0.149}) {
    EXPECT_TRUE(std::isfinite(collision_at(plain, {x, 0.01}).collision));
    EXPECT_EQ(collision_at(plain, {x, 0.01}).margin, 0.0);
  }
  EXPECT_NEAR(collision_at(plain, {-0.051, 0.01}).collision, 0.60, 1e-6);
  for (const double x : {-0.049, 0.0, 0.049}) {
    EXPECT_FALSE(std::isfinite(collision_at(plain, {x, 0.01}).collision));
    EXPECT_EQ(collision_at(plain, {x, 0.01}).margin, 0.0);
  }
}
}  // namespace
}  // namespace mppi_unicycle
