#include "mppi_unicycle/no_drive.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace mppi_unicycle
{
namespace
{
constexpr double pi = 3.14159265358979323846;

Polygon square(double x = 0.0, double y = 0.0)
{
  return {{x, y}, {x + 1.0, y}, {x + 1.0, y + 1.0}, {x, y + 1.0}};
}
}  // namespace

TEST(NoDriveAreas, RejectsInvalidPolygonsWithoutLosingPreviousAreas)
{
  NoDriveAreas areas;
  areas.set({square()});
  for (const Polygon & polygon : {
      Polygon{}, Polygon{{0, 0}, {1, 0}}, Polygon{{0, 0}, {1, 0}, {2, 0}},
      Polygon{{0, 0}, {1, 0}, {1, 1}, {0, 0}},
      Polygon{{0, 0}, {1, 0}, {1, 0}, {0, 1}},
      Polygon{{0, 0}, {1, 1}, {0, 1}, {1, 0}},
      Polygon{{0, 0}, {2, 0}, {1, 0}, {1, 1}},
      Polygon{{0, 0}, {1, 0}, {1, std::numeric_limits<double>::infinity()}}})
  {
    EXPECT_THROW(areas.set({polygon}), std::invalid_argument);
    EXPECT_TRUE(areas.collides(0.5, 0.5, 0.0));
  }
  areas.set({});
  EXPECT_TRUE(areas.empty());
  EXPECT_FALSE(areas.collides(0.5, 0.5, 0.0));
}

TEST(NoDriveAreas, IncludesBoundariesForBothWindings)
{
  auto polygon = square();
  for (int winding = 0; winding < 2; ++winding) {
    NoDriveAreas areas;
    areas.set({polygon});
    EXPECT_TRUE(areas.collides(0.5, 0.5, 0.0));
    EXPECT_TRUE(areas.collides(0.0, 0.5, 0.0));
    EXPECT_TRUE(areas.collides(1.0, 1.0, 0.0));
    EXPECT_FALSE(areas.collides(1.01, 0.5, 0.0));
    std::reverse(polygon.begin(), polygon.end());
  }
}

TEST(NoDriveAreas, HandlesConcavePolygonsAndSeveralAreas)
{
  NoDriveAreas areas;
  areas.set({{{0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}}, square(5.0, 5.0)});
  EXPECT_TRUE(areas.collides(0.5, 1.5, 0.0));
  EXPECT_FALSE(areas.collides(1.5, 1.5, 0.0));
  EXPECT_TRUE(areas.collides(5.5, 5.5, 0.0));
  EXPECT_FALSE(areas.crosses(1.5, 1.5, 0.0, 2.5, 1.5, 0.0));
  EXPECT_TRUE(areas.crosses(1.5, 1.5, 0.0, 1.5, -0.5, 0.0));
}

TEST(NoDriveAreas, SweepsAcrossThinPolygonsBetweenFreeEndpoints)
{
  NoDriveAreas areas;
  areas.set({{{0.4999, -1.0}, {0.5001, -1.0}, {0.5001, 1.0}, {0.4999, 1.0}}});
  EXPECT_FALSE(areas.collides(0.0, 0.0, 0.0));
  EXPECT_FALSE(areas.collides(1.0, 0.0, 0.0));
  EXPECT_TRUE(areas.crosses(0.0, 0.0, 0.0, 1.0, 0.0, 0.0));
  EXPECT_TRUE(areas.crosses(1.0, 0.0, 0.0, 0.0, 0.0, 0.0));
}

TEST(NoDriveAreas, CoversTheBodyAndTheContinuousSweptCircle)
{
  NoDriveAreas areas;
  areas.set({square()});
  areas.set_footprint({-0.4, 0.0, 0.4}, 0.2);
  EXPECT_TRUE(areas.collides(-0.6, 0.5, 0.0));
  EXPECT_FALSE(areas.collides(-0.61, 0.5, 0.0));
  EXPECT_TRUE(areas.crosses(-1.0, -0.2, 0.0, 2.0, -0.2, 0.0));
  EXPECT_FALSE(areas.crosses(-1.0, -0.21, 0.0, 2.0, -0.21, 0.0));
  EXPECT_THROW(areas.set_footprint({}, 0.2), std::invalid_argument);
  EXPECT_THROW(areas.set_footprint({0.0}, -0.2), std::invalid_argument);
}

TEST(NoDriveAreas, CoversACircleThatSwingsIntoAnAreaDuringRotation)
{
  NoDriveAreas areas;
  areas.set({{{0.69, 0.69}, {0.73, 0.69}, {0.73, 0.73}, {0.69, 0.73}}});
  areas.set_footprint({1.0}, 0.0);
  EXPECT_FALSE(areas.collides(0.0, 0.0, 0.0));
  EXPECT_FALSE(areas.collides(0.0, 0.0, 0.5 * pi));
  EXPECT_TRUE(areas.crosses(0.0, 0.0, 0.0, 0.0, 0.0, 0.5 * pi));
  EXPECT_TRUE(areas.crosses(0.0, 0.0, 0.5 * pi, 0.0, 0.0, 0.0));
}

TEST(NoDriveAreas, UsesTheShortYawChangeAcrossTheWrap)
{
  NoDriveAreas areas;
  areas.set({square(0.5, -0.5)});
  areas.set_footprint({1.0}, 0.01);
  EXPECT_FALSE(areas.crosses(0.0, 0.0, pi - 0.01, 0.0, 0.0, -pi + 0.01));
  EXPECT_TRUE(areas.collides(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0));
}

TEST(NoDriveAreas, CoversTheSagittaOfACircularBaseMotion)
{
  NoDriveAreas areas;
  areas.set({{{0.69, 0.69}, {0.73, 0.69}, {0.73, 0.73}, {0.69, 0.73}}});
  EXPECT_FALSE(areas.collides(1.0, 0.0, 0.5 * pi));
  EXPECT_FALSE(areas.collides(0.0, 1.0, pi));
  EXPECT_TRUE(areas.crosses(1.0, 0.0, 0.5 * pi, 0.0, 1.0, pi));
}
}  // namespace mppi_unicycle
