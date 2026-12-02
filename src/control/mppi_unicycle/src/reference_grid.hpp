#pragma once

#include "mppi_unicycle/core.hpp"

#include <grid_map_core/GridMap.hpp>

#include <limits>

namespace mppi_unicycle
{
constexpr auto distance_layer = "distance_error";
constexpr auto yaw_layer = "ref_yaw";

inline MapCost reference_at(
  const grid_map::GridMap & map, const grid_map::Position & position, double outside_distance)
{
  MapCost cost;
  cost.distance = outside_distance;
  cost.ref_yaw = std::numeric_limits<double>::quiet_NaN();
  if (map.isInside(position)) {
    cost.distance = map.atPosition(
      distance_layer, position, grid_map::InterpolationMethods::INTER_LINEAR);
    // Yaw wraps at +/- pi. Linear interpolation would point the wrong way at that boundary.
    cost.ref_yaw = map.atPosition(
      yaw_layer, position, grid_map::InterpolationMethods::INTER_NEAREST);
  }
  return cost;
}
}  // namespace mppi_unicycle
