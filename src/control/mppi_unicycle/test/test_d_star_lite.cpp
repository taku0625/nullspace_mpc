#include "mppi_unicycle/d_star_lite.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <queue>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

namespace mppi_unicycle
{
namespace
{
constexpr double ahead = 0.10, diagonal = 0.1118, sideways = 0.15;
constexpr double unreachable = std::numeric_limits<double>::infinity();

using Heading = DStarLite::Heading;

// Length of a step between two nodes, or nothing for nodes that no step joins.
double step_length(const DStarLite::Node & from, const DStarLite::Node & to)
{
  const int columns = to.column - from.column, rows = std::abs(to.row - from.row);
  if (columns == 1 && rows == 0) {
    return ahead;
  }
  if (columns == 1 && rows == 1) {
    return diagonal;
  }
  return columns == 0 && rows == 1 ? sideways : unreachable;
}

// The heading of the robot on a step: along the route to the next column, turned to the side
// within a column.
Heading step_heading(const DStarLite::Node & from, const DStarLite::Node & to)
{
  return to.column != from.column ? Heading::along : to.row > from.row ? Heading::up : Heading::down;
}

struct Start
{
  DStarLite::Node node;
  Heading heading{Heading::along};
};

// Cost of a step, or nothing where it cannot be taken: onto a node that is blocked for its
// heading, or from one that is, unless the robot stands there with that heading already.
double step_cost(
  const DStarLite & search, const Start & start, const DStarLite::Node & from,
  const DStarLite::Node & to)
{
  const auto heading = step_heading(from, to);
  const bool at_start = from.column == start.node.column && from.row == start.node.row;
  if (!std::isfinite(search.weight(from.column, from.row, heading)) &&
    !(at_start && heading == start.heading))
  {
    return unreachable;
  }
  return step_length(from, to) * search.weight(to.column, to.row, heading);
}

// What the search has to find, worked out anew with Dijkstra's algorithm from the start.
struct Expected
{
  bool arrives;
  int column;  // Column in which the cheapest way ends.
  double cost;  // Cost of the way up to there.
};

Expected expected(const DStarLite & search, int end_row, const Start & start)
{
  const int columns = search.columns(), rows = search.rows();
  std::vector<double> cost(columns * rows, unreachable);
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  cost[start.node.column * rows + start.node.row] = 0.0;
  queue.push({0.0, start.node.column * rows + start.node.row});
  while (!queue.empty()) {
    const auto [reached, node] = queue.top();
    queue.pop();
    if (reached > cost[node]) {
      continue;
    }
    const DStarLite::Node from{node / rows, node % rows};
    for (const auto & [column, row] : {std::pair{1, 0}, {1, 1}, {1, -1}, {0, 1}, {0, -1}}) {
      const DStarLite::Node to{from.column + column, from.row + row};
      if (to.column >= columns || to.row < 0 || to.row >= rows) {
        continue;
      }
      const double next = reached + step_cost(search, start, from, to);
      if (next < cost[to.column * rows + to.row]) {
        cost[to.column * rows + to.row] = next;
        queue.push({next, to.column * rows + to.row});
      }
    }
  }
  // A way that arrives counts before every other one, then the one that ends in the farthest
  // column, and among these the cheapest.
  Expected result{false, start.node.column, unreachable};
  int least = columns + 1;
  for (int column = start.node.column; column < columns; ++column) {
    for (int row = 0; row < rows; ++row) {
      const double reached = cost[column * rows + row];
      const bool arrives = column == columns - 1 && (end_row < 0 || row == end_row);
      const int rank = arrives ? 0 : columns - column;
      if (std::isfinite(reached) && (rank < least || (rank == least && reached < result.cost))) {
        least = rank;
        result = {arrives, column, reached};
      }
    }
  }
  return result;
}

// Checks the way of the last plan() and returns its cost.
double way_cost(const DStarLite & search, const Start & start)
{
  const auto & way = search.way();
  EXPECT_FALSE(way.empty());
  if (way.empty()) {
    return unreachable;
  }
  EXPECT_EQ(way.front().column, start.node.column);
  EXPECT_EQ(way.front().row, start.node.row);
  double cost = 0.0;
  for (std::size_t i = 1; i < way.size(); ++i) {
    EXPECT_TRUE(std::isfinite(step_length(way[i - 1], way[i])));
    const double step = step_cost(search, start, way[i - 1], way[i]);
    EXPECT_TRUE(std::isfinite(step));
    cost += step;
  }
  return cost;
}

void expect_cheapest_way(const DStarLite & search, int end_row, const Start & start)
{
  const auto wanted = expected(search, end_row, start);
  const double cost = way_cost(search, start);
  ASSERT_FALSE(search.way().empty());
  EXPECT_EQ(search.arrives(), wanted.arrives);
  EXPECT_EQ(search.way().back().column, wanted.column);
  EXPECT_NEAR(cost, wanted.cost, 1e-9);
  if (wanted.arrives) {
    EXPECT_NEAR(search.cost(), wanted.cost, 1e-9);
    if (end_row >= 0) {
      EXPECT_EQ(search.way().back().row, end_row);
    }
  }
}

double random_weight(std::mt19937 & random, double blocked_share)
{
  std::uniform_real_distribution<double> share(0.0, 1.0);
  if (share(random) < blocked_share) {
    return DStarLite::blocked;
  }
  return share(random) < 0.5 ? 1.0 : 1.0 + 20.0 * share(random);
}

// Gives a node a weight for every heading, the same one for all of them in half of the cases.
void set_random_weights(
  DStarLite & search, std::mt19937 & random, int column, int row, double blocked_share)
{
  if (random() % 2 == 0) {
    search.set_weight(column, row, random_weight(random, blocked_share));
    return;
  }
  for (const auto heading : {Heading::along, Heading::up, Heading::down}) {
    search.set_weight(column, row, heading, random_weight(random, blocked_share));
  }
}

Heading random_heading(std::mt19937 & random)
{
  return std::array{Heading::along, Heading::along, Heading::up, Heading::down,
           Heading::none}[random() % 5];
}
}  // namespace

TEST(DStarLite, FindsTheCheapestWayOnRandomLattices)
{
  std::mt19937 random(1);
  for (int round = 0; round < 300; ++round) {
    SCOPED_TRACE(round);
    const int columns = 1 + random() % 30, rows = 1 + random() % 15;
    const int end_row = round % 3 == 0 ? static_cast<int>(random() % rows) : -1;
    DStarLite search(ahead, diagonal, sideways);
    search.reset(columns, rows, end_row);
    const double blocked_share = round % 4 == 0 ? 0.35 : 0.1;
    for (int column = 0; column < columns; ++column) {
      for (int row = 0; row < rows; ++row) {
        set_random_weights(search, random, column, row, blocked_share);
      }
    }
    const Start start{
      {static_cast<int>(random() % columns), static_cast<int>(random() % rows)},
      random_heading(random)};
    ASSERT_TRUE(search.plan(start.node.column, start.node.row, start.heading));
    expect_cheapest_way(search, end_row, start);
  }
}

TEST(DStarLite, RepairsTheWayAfterWeightsChangeAndTheStartMoves)
{
  std::mt19937 random(2);
  std::size_t repaired = 0, anew = 0;
  for (int round = 0; round < 40; ++round) {
    SCOPED_TRACE(round);
    const int columns = 40, rows = 21;
    const int end_row = round % 2 == 0 ? rows / 2 : -1;
    DStarLite search(ahead, diagonal, sideways);
    search.reset(columns, rows, end_row);
    for (int column = 0; column < columns; ++column) {
      for (int row = 0; row < rows; ++row) {
        set_random_weights(search, random, column, row, round % 4 == 0 ? 0.3 : 0.08);
      }
    }
    Start start{{0, static_cast<int>(random() % rows)}, random_heading(random)};
    ASSERT_TRUE(search.plan(start.node.column, start.node.row, start.heading));
    expect_cheapest_way(search, end_row, start);
    for (int move = 0; move < 60; ++move) {
      SCOPED_TRACE(move);
      // The start moves on like a robot that follows the way roughly: mostly ahead, sometimes
      // aside, and now and then not at all. Now and then the robot turns.
      if (random() % 4 != 0) {
        start.node.column =
          std::min(start.node.column + static_cast<int>(random() % 2), columns - 1);
        start.node.row =
          std::clamp(start.node.row + static_cast<int>(random() % 3) - 1, 0, rows - 1);
      }
      if (random() % 3 == 0) {
        start.heading = random_heading(random);
      }
      // A few weights change, most of them within some columns ahead of the start, as the
      // obstacles of a costmap do.
      const int changes = random() % 12;
      for (int change = 0; change < changes; ++change) {
        const int column = random() % 5 == 0 ? random() % columns :
          std::min(start.node.column + static_cast<int>(random() % 12), columns - 1);
        set_random_weights(search, random, column, random() % rows, 0.3);
      }
      ASSERT_TRUE(search.plan(start.node.column, start.node.row, start.heading));
      expect_cheapest_way(search, end_row, start);
      repaired += search.expansions();

      // The same lattice searched from nothing gives the same way cost with more work.
      DStarLite fresh(ahead, diagonal, sideways);
      fresh.reset(columns, rows, end_row);
      for (int column = 0; column < columns; ++column) {
        for (int row = 0; row < rows; ++row) {
          for (const auto heading : {Heading::along, Heading::up, Heading::down}) {
            fresh.set_weight(column, row, heading, search.weight(column, row, heading));
          }
        }
      }
      ASSERT_TRUE(fresh.plan(start.node.column, start.node.row, start.heading));
      EXPECT_EQ(fresh.arrives(), search.arrives());
      EXPECT_NEAR(way_cost(fresh, start), way_cost(search, start), 1e-9);
      anew += fresh.expansions();
    }
  }
  EXPECT_LT(repaired, anew / 2);
}

TEST(DStarLite, LeavesTheCostsItDoesNotNeedAlone)
{
  // The centre row costs the least, as the route does among the offsets of a detour. An
  // obstacle blocks some rows of one column.
  const int columns = 60, rows = 21, centre = 10;
  const auto lay = [&](DStarLite & search, int low, int high) {
      for (int column = 0; column < columns; ++column) {
        for (int row = 0; row < rows; ++row) {
          search.set_weight(
            column, row, column == 9 && row >= low && row <= high ?
            DStarLite::blocked : 1.0 + 0.5 * std::abs(row - centre));
        }
      }
    };
  DStarLite search(ahead, diagonal, sideways);
  search.reset(columns, rows);
  lay(search, 1, 0);
  ASSERT_TRUE(search.plan(0, centre));
  EXPECT_TRUE(search.arrives());
  EXPECT_NEAR(search.cost(), 59 * ahead, 1e-9);
  EXPECT_GE(search.expansions(), 59u);
  // Nothing changed: nothing is worked out again.
  ASSERT_TRUE(search.plan(0, centre));
  EXPECT_EQ(search.expansions(), 0u);

  // The obstacle appears on the way, and then moves to and fro by a row while the start
  // moves on, as an obstacle does that is seen in a neighbouring cell from scan to scan.
  int low = centre - 2, high = centre + 2;
  for (int step = 0; step < 8; ++step) {
    SCOPED_TRACE(step);
    if (step > 0) {
      low += step % 2 == 1 ? 1 : -1;
      high += step % 2 == 1 ? 1 : -1;
    }
    lay(search, low, high);
    ASSERT_TRUE(search.plan(step, centre));
    DStarLite anew(ahead, diagonal, sideways);
    anew.reset(columns, rows);
    lay(anew, low, high);
    ASSERT_TRUE(anew.plan(step, centre));
    EXPECT_TRUE(search.arrives());
    EXPECT_NEAR(search.cost(), anew.cost(), 1e-9);
    EXPECT_GT(search.cost(), (59 - step) * ahead);
    for (const auto & node : search.way()) {
      EXPECT_FALSE(node.column == 9 && node.row >= low && node.row <= high);
    }
    if (step == 0) {
      // The way around it costs more than the way before, so nodes all along the lattice
      // have to be looked at for the first time. That is no more work than a new search.
      EXPECT_GT(search.expansions(), 0u);
      EXPECT_LE(search.expansions(), anew.expansions());
    } else {
      // From then on the costs behind the obstacle stay, and only the ones before it are
      // repaired.
      EXPECT_LT(10 * search.expansions(), anew.expansions());
    }
  }

  // The obstacle leaves, and the way is straight again.
  lay(search, 1, 0);
  ASSERT_TRUE(search.plan(8, centre));
  EXPECT_LT(search.expansions(), 30u);
  EXPECT_NEAR(search.cost(), 51 * ahead, 1e-9);
}

TEST(DStarLite, TakesRampsAndStepsSidewaysOnlyWhereTheyAreBlocked)
{
  DStarLite search(ahead, diagonal, sideways);
  search.reset(12, 9);
  // A wall over the rows 2 to 6 of column 4. The way leaves the centre row on a ramp.
  for (int row = 2; row <= 6; ++row) {
    search.set_weight(4, row, DStarLite::blocked);
  }
  ASSERT_TRUE(search.plan(0, 4));
  EXPECT_TRUE(search.arrives());
  for (std::size_t i = 1; i < search.way().size(); ++i) {
    EXPECT_EQ(search.way()[i].column, search.way()[i - 1].column + 1);
  }
  // From right in front of the wall, only steps sideways lead around it.
  ASSERT_TRUE(search.plan(3, 4));
  EXPECT_TRUE(search.arrives());
  const auto & way = search.way();
  ASSERT_GT(way.size(), 4u);
  EXPECT_EQ(way[1].column, 3);
  EXPECT_EQ(way[2].column, 3);
  EXPECT_EQ(way[3].column, 4);
  EXPECT_NEAR(search.cost(), 2 * sideways + diagonal + 7 * ahead, 1e-9);
  // Where two ways cost the same, the one to the higher row is taken.
  EXPECT_EQ(way[3].row, 7);
}

TEST(DStarLite, TurnsOnlyWhereTheRobotCanStandWithTheNewHeading)
{
  // A wall over the rows 2 to 6 of column 4, as above, with the start right in front of it.
  DStarLite search(ahead, diagonal, sideways);
  const auto lay = [&search] {
      search.reset(12, 9);
      for (int row = 2; row <= 6; ++row) {
        search.set_weight(4, row, DStarLite::blocked);
      }
    };
  lay();
  ASSERT_TRUE(search.plan(3, 4));
  EXPECT_EQ(search.way()[3].row, 7);
  // The robot cannot turn to the higher rows where it stands. It goes around the other end.
  search.set_weight(3, 4, Heading::up, DStarLite::blocked);
  ASSERT_TRUE(search.plan(3, 4));
  EXPECT_TRUE(search.arrives());
  EXPECT_EQ(search.way()[1].row, 3);
  EXPECT_EQ(search.way()[3].row, 1);
  // A robot that stands turned that way already needs no turn there.
  ASSERT_TRUE(search.plan(3, 4, Heading::up));
  EXPECT_EQ(search.way()[1].row, 5);
  EXPECT_EQ(search.way()[3].row, 7);
  expect_cheapest_way(search, -1, {{3, 4}, Heading::up});

  // With row 6 of the wall open, the robot turns back along the route in row 5 and passes
  // there. Where it cannot stand along the route in row 5, it steps on to row 6 and turns
  // there.
  lay();
  search.set_weight(4, 6, 1.0);
  ASSERT_TRUE(search.plan(3, 4));
  EXPECT_EQ(search.way()[1].row, 5);
  EXPECT_EQ(search.way()[2].column, 4);
  EXPECT_EQ(search.way()[2].row, 6);
  search.set_weight(3, 5, Heading::along, DStarLite::blocked);
  ASSERT_TRUE(search.plan(3, 4));
  ASSERT_GT(search.way().size(), 4u);
  EXPECT_EQ(search.way()[2].column, 3);
  EXPECT_EQ(search.way()[2].row, 6);
  EXPECT_EQ(search.way()[3].column, 4);
  expect_cheapest_way(search, -1, {{3, 4}, Heading::along});

  // A node that the robot cannot stand on turned to the higher rows is neither entered nor
  // left on a step that way. From the column before, the way leads around the other end.
  lay();
  search.set_weight(3, 5, Heading::up, DStarLite::blocked);
  ASSERT_TRUE(search.plan(3, 4));
  EXPECT_EQ(search.way()[1].row, 3);
  ASSERT_TRUE(search.plan(2, 4));
  EXPECT_EQ(search.way()[1].row, 3);
  EXPECT_NEAR(search.cost(), 2 * diagonal + sideways + 7 * ahead, 1e-9);
  expect_cheapest_way(search, -1, {{2, 4}, Heading::along});
}

TEST(DStarLite, LeadsAsFarAsItGetsWhereNoWayArrives)
{
  DStarLite search(ahead, diagonal, sideways);
  search.reset(20, 7, 3);
  for (int row = 0; row < 7; ++row) {
    search.set_weight(12, row, DStarLite::blocked);
    search.set_weight(11, row, row == 5 ? 1.0 : 4.0);
  }
  ASSERT_TRUE(search.plan(2, 3));
  EXPECT_FALSE(search.arrives());
  EXPECT_EQ(search.way().back().column, 11);
  EXPECT_EQ(search.way().back().row, 5);
  expect_cheapest_way(search, 3, {{2, 3}});

  // The wall opens beside the end row, and the way arrives at that row.
  search.set_weight(12, 0, 2.0);
  ASSERT_TRUE(search.plan(3, 3));
  EXPECT_TRUE(search.arrives());
  EXPECT_EQ(search.way().back().column, 19);
  EXPECT_EQ(search.way().back().row, 3);
  expect_cheapest_way(search, 3, {{3, 3}});

  // A start in the last column arrives sideways, and one enclosed by walls stays where it is.
  ASSERT_TRUE(search.plan(19, 0));
  EXPECT_TRUE(search.arrives());
  EXPECT_NEAR(search.cost(), 3 * sideways, 1e-9);
  search.set_weight(19, 1, DStarLite::blocked);
  ASSERT_TRUE(search.plan(19, 0));
  EXPECT_FALSE(search.arrives());
  ASSERT_EQ(search.way().size(), 1u);
}

TEST(DStarLite, StartsAnewFromAnEarlierColumnAndOnANewLattice)
{
  std::mt19937 random(3);
  DStarLite search(ahead, diagonal, sideways);
  EXPECT_TRUE(search.empty());
  EXPECT_FALSE(search.plan(0, 0));
  search.reset(25, 11, 5);
  for (int column = 0; column < 25; ++column) {
    for (int row = 0; row < 11; ++row) {
      search.set_weight(column, row, random_weight(random, 0.1));
    }
  }
  ASSERT_TRUE(search.plan(10, 2));
  expect_cheapest_way(search, 5, {{10, 2}});
  ASSERT_TRUE(search.plan(4, 8));
  expect_cheapest_way(search, 5, {{4, 8}});
  EXPECT_FALSE(search.plan(25, 0));
  EXPECT_FALSE(search.plan(0, 11));
  EXPECT_TRUE(search.way().empty());

  search.reset(5, 3);
  EXPECT_EQ(search.weight(2, 1), 1.0);
  ASSERT_TRUE(search.plan(0, 0));
  EXPECT_NEAR(search.cost(), 4 * ahead, 1e-9);
  search.clear();
  EXPECT_TRUE(search.empty());
  EXPECT_FALSE(search.plan(0, 0));
}

TEST(DStarLite, RejectsStepsAndWeightsItCannotSearchWith)
{
  EXPECT_THROW(DStarLite(0.0, 0.1, 0.1), std::invalid_argument);
  EXPECT_THROW(DStarLite(0.1, 0.05, 0.1), std::invalid_argument);
  EXPECT_THROW(DStarLite(0.1, 0.3, 0.1), std::invalid_argument);
  EXPECT_THROW(DStarLite(0.1, 0.1, 0.0), std::invalid_argument);
  DStarLite search(ahead, diagonal, sideways);
  EXPECT_THROW(search.reset(0, 3), std::invalid_argument);
  EXPECT_THROW(search.reset(3, 3, 3), std::invalid_argument);
  search.reset(3, 3);
  EXPECT_THROW(search.set_weight(3, 0, 1.0), std::out_of_range);
  EXPECT_THROW(search.set_weight(0, 0, 0.5), std::invalid_argument);
  EXPECT_THROW(
    search.set_weight(0, 0, std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
  EXPECT_THROW(search.weight(0, 3), std::out_of_range);
  EXPECT_THROW(search.set_weight(0, 0, Heading::none, 1.0), std::invalid_argument);
}
}  // namespace mppi_unicycle
