#pragma once

#include "mppi_unicycle/core.hpp"

#include <grid_map_core/GridMap.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace mppi_unicycle
{
// Layers of the collision costmap: the cells of the occupancy grid, how deep each cell lies in
// the margin around an obstacle, and the largest of these depths on the cell and around it.
constexpr auto collision_layer = "collision_cost";
constexpr auto margin_layer = "margin_depth";
constexpr auto margin_reach_layer = "margin_reach";
// A position lies in a margin where the depth, interpolated between the cells, is above half
// of the smallest depth of a cell. Between a cell at the edge of a margin and a free cell that
// is the border of the two.
constexpr double margin_edge = 0.5 / 27.0;

// Adds the depth in the margin of an obstacle to a collision costmap. A cell from 101 to 127
// lies in a margin, the deeper the larger. The depth is 0 on the cells with a cost from 0 to
// 98, and 1 on every other cell: one of 99 or 100, an unknown one and one with another value.
// A costmap without a cell of a margin has no depth anywhere.
inline void add_margin_depth(grid_map::GridMap & map)
{
  const grid_map::Matrix & cost = map[collision_layer];
  const bool margins = cost.unaryExpr(
    [](float value) {return value > 100.0F && value <= 127.0F ? 1.0F : 0.0F;}).maxCoeff() > 0.0F;
  grid_map::Matrix depth = grid_map::Matrix::Zero(cost.rows(), cost.cols());
  if (margins) {
    depth = cost.unaryExpr(
      [](float value) {
        if (std::isfinite(value) && value >= 0.0F && value < 99.0F) {
          return 0.0F;
        }
        return value > 100.0F && value <= 127.0F ? (value - 100.0F) / 27.0F : 1.0F;
      });
  }
  // The depth of a position is interpolated between its cell and the ones around it.
  grid_map::Matrix reach = depth;
  for (Eigen::Index row = 0; row < depth.rows(); ++row) {
    for (Eigen::Index column = 0; column < depth.cols(); ++column) {
      const Eigen::Index top = std::max<Eigen::Index>(row - 1, 0);
      const Eigen::Index left = std::max<Eigen::Index>(column - 1, 0);
      const Eigen::Index bottom = std::min<Eigen::Index>(row + 1, depth.rows() - 1);
      const Eigen::Index right = std::min<Eigen::Index>(column + 1, depth.cols() - 1);
      reach(row, column) =
        depth.block(top, left, bottom - top + 1, right - left + 1).maxCoeff();
    }
  }
  map.add(margin_layer, depth);
  map.add(margin_reach_layer, reach);
}

// The value of a layer at a position, interpolated between the cell of the position, which
// the index names, and the three cells next to it on the side of the position. At the border
// of the grid the cell takes the place of the ones beyond it.
inline double interpolated(
  const grid_map::GridMap & map, const char * layer, const grid_map::Position & position,
  const grid_map::Index & index)
{
  const grid_map::Matrix & data = map[layer];
  if (!map.isDefaultStartIndex()) {
    // The cells of a map that was moved are not stored side by side.
    return data(index(0), index(1));
  }
  grid_map::Position center;
  map.getPosition(index, center);
  // The indices grow against the axes of the map.
  const int row = std::clamp(
    index(0) + (position.x() >= center.x() ? -1 : 1), 0, map.getSize()(0) - 1);
  const int column = std::clamp(
    index(1) + (position.y() >= center.y() ? -1 : 1), 0, map.getSize()(1) - 1);
  const double along = std::min(std::abs(position.x() - center.x()) / map.getResolution(), 1.0);
  const double across = std::min(std::abs(position.y() - center.y()) / map.getResolution(), 1.0);
  return (1.0 - along) * (1.0 - across) * data(index(0), index(1)) +
         along * (1.0 - across) * data(row, index(1)) +
         (1.0 - along) * across * data(index(0), column) + along * across * data(row, column);
}

// The cost under a position for the solver. The robot must not be on a cell of 99 or 100, on
// an unknown cell or outside the grid. The depth in a margin is interpolated between the
// cells, so that it changes as gradually as the distance to the obstacle does, and falls to
// nothing on the way out of the margin.
inline MapCost collision_at(const grid_map::GridMap & map, const grid_map::Position & position)
{
  MapCost cell;
  cell.collision = std::numeric_limits<double>::infinity();
  grid_map::Index index;
  if (!map.getIndex(position, index)) {
    return cell;
  }
  const double cost = map.at(collision_layer, index);
  const bool graded = std::isfinite(cost) && cost >= 0.0 && cost < 99.0;
  const bool in_margin = cost > 100.0 && cost <= 127.0;
  if ((!graded && !in_margin) || !map.exists(margin_layer) || !map.exists(margin_reach_layer)) {
    if (graded) {
      cell.collision = cost / 100.0;
    }
    return cell;
  }
  double depth = 0.0;
  if (map.at(margin_reach_layer, index) > 0.0F) {
    depth = interpolated(map, margin_layer, position, index);
    depth = std::isfinite(depth) ? std::min(depth, 1.0) : 1.0;
  }
  if (in_margin || depth > margin_edge) {
    cell.margin = std::max(depth, margin_edge);
  } else {
    cell.collision = cost / 100.0;
  }
  return cell;
}
}  // namespace mppi_unicycle
