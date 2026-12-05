#include "mppi_unicycle/d_star_lite.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mppi_unicycle
{
namespace
{
constexpr double unknown = std::numeric_limits<double>::infinity();
// Cost of a way that does not arrive, for each column that it ends before the last one and
// once for ending at all. It is above the cost of every way that arrives, so such a way is
// taken only where none arrives, and then the one that ends in the farthest column.
constexpr double short_cost = 1e6;
// Share of the least cost between two nodes that their estimate takes. A node whose cost has
// to be worked out again comes before the start in the queue when its cost and the estimate
// from the start add up to less than the cost of the start. On a way of weight 1 the two are
// equal but for the rounding of the sums, which could then leave the node out. With the
// estimate a little lower, it comes first by far more than the sums are rounded by.
constexpr double estimate_share = 0.999;
}  // namespace

DStarLite::DStarLite(double ahead, double diagonal, double sideways)
: ahead_(ahead), diagonal_(diagonal), sideways_(sideways)
{
  // The estimate of the cost between two nodes takes a diagonal step for the cheapest way to
  // change the row on the way to the next column.
  if (!(ahead > 0.0) || !(sideways > 0.0) || !(diagonal >= ahead) ||
    !(diagonal <= ahead + sideways) || !std::isfinite(ahead + sideways))
  {
    throw std::invalid_argument(
            "A diagonal step must be as long as a step ahead or longer, and no longer than a "
            "step ahead and one sideways");
  }
}

void DStarLite::reset(int columns, int rows, int end_row)
{
  if (columns < 1 || rows < 1 || end_row >= rows) {
    throw std::invalid_argument("The lattice needs a column, a row and an end row within it");
  }
  columns_ = columns;
  rows_ = rows;
  end_row_ = end_row;
  weight_.assign(static_cast<std::size_t>(columns) * rows, 1.0);
  blocked_edges_.assign(weight_.size(), {});
  searching_ = false;
  changed_.clear();
  changed_edges_.clear();
  way_.clear();
  expansions_ = 0;
}

void DStarLite::clear()
{
  columns_ = rows_ = 0;
  weight_.clear();
  blocked_edges_.clear();
  searching_ = false;
  changed_.clear();
  changed_edges_.clear();
  way_.clear();
  expansions_ = 0;
}

void DStarLite::set_weight(int column, int row, double weight)
{
  if (column < 0 || column >= columns_ || row < 0 || row >= rows_) {
    throw std::out_of_range("The node lies outside the lattice");
  }
  if (!(weight >= 1.0)) {
    throw std::invalid_argument("The weight of a node must be 1 or more");
  }
  const int node = index(column, row);
  if (weight_[node] != weight) {
    weight_[node] = weight;
    if (searching_) {
      changed_.push_back(node);
    }
  }
}

double DStarLite::weight(int column, int row) const
{
  if (column < 0 || column >= columns_ || row < 0 || row >= rows_) {
    throw std::out_of_range("The node lies outside the lattice");
  }
  return weight_[index(column, row)];
}

int DStarLite::edge_slot(int from_column, int from_row, int to_column, int to_row) const
{
  if (from_column < 0 || from_column >= columns_ || from_row < 0 || from_row >= rows_ ||
    to_column < 0 || to_column >= columns_ || to_row < 0 || to_row >= rows_)
  {
    throw std::out_of_range("The edge lies outside the lattice");
  }
  const int ahead = to_column - from_column, aside = to_row - from_row;
  if (ahead == 1 && std::abs(aside) <= 1) {
    return aside == 0 ? 0 : aside > 0 ? 1 : 2;
  }
  if (ahead == 0 && std::abs(aside) == 1) {
    return aside > 0 ? 3 : 4;
  }
  throw std::invalid_argument("The edge must be a directed neighboring step");
}

void DStarLite::set_edge_blocked(
  int from_column, int from_row, int to_column, int to_row, bool blocked)
{
  const int slot = edge_slot(from_column, from_row, to_column, to_row);
  const int node = index(from_column, from_row);
  if (blocked_edges_[node][slot] != blocked) {
    blocked_edges_[node][slot] = blocked;
    if (searching_) {
      changed_edges_.push_back(node);
    }
  }
}

bool DStarLite::edge_blocked(int from_column, int from_row, int to_column, int to_row) const
{
  const int slot = edge_slot(from_column, from_row, to_column, to_row);
  return blocked_edges_[index(from_column, from_row)][slot];
}

int DStarLite::steps_from(int node, Step * steps) const
{
  const int column = node / rows_, row = node % rows_;
  int count = 0;
  // Where two steps cost the same, the first one here is taken.
  if (column + 1 < columns_) {
    steps[count++] = {node + rows_, ahead_};
    if (row + 1 < rows_) {
      steps[count++] = {node + rows_ + 1, diagonal_};
    }
    if (row > 0) {
      steps[count++] = {node + rows_ - 1, diagonal_};
    }
  }
  if (row + 1 < rows_) {
    steps[count++] = {node + 1, sideways_};
  }
  if (row > 0) {
    steps[count++] = {node - 1, sideways_};
  }
  return count;
}

int DStarLite::steps_to(int node, Step * steps) const
{
  const int column = node / rows_, row = node % rows_;
  int count = 0;
  if (column > 0) {
    steps[count++] = {node - rows_, ahead_};
    if (row > 0) {
      steps[count++] = {node - rows_ - 1, diagonal_};
    }
    if (row + 1 < rows_) {
      steps[count++] = {node - rows_ + 1, diagonal_};
    }
  }
  if (row > 0) {
    steps[count++] = {node - 1, sideways_};
  }
  if (row + 1 < rows_) {
    steps[count++] = {node + 1, sideways_};
  }
  return count;
}

double DStarLite::ending(int node) const
{
  const int column = node / rows_, row = node % rows_;
  if (column == columns_ - 1 && (end_row_ < 0 || row == end_row_)) {
    return 0.0;
  }
  return short_cost * (columns_ - column);
}

double DStarLite::estimate(int from, int to) const
{
  // The cost of the cheapest way between the nodes if every weight were 1, or a little
  // less. No way costs less, and the estimates of two legs are never below the estimate of
  // the whole, which D* Lite relies on.
  const int ahead = to / rows_ - from / rows_;
  if (ahead < 0) {
    return unknown;
  }
  const int aside = std::abs(to % rows_ - from % rows_);
  const int diagonal = std::min(ahead, aside);
  return estimate_share *
         (diagonal * diagonal_ + (ahead - diagonal) * ahead_ + (aside - diagonal) * sideways_);
}

DStarLite::Key DStarLite::key(int node) const
{
  const double onward = std::min(g_[node], rhs_[node]);
  return {onward + estimate(start_, node) + km_, onward};
}

void DStarLite::start_search()
{
  const int nodes = static_cast<int>(weight_.size());
  g_.assign(nodes, unknown);
  rhs_.resize(nodes);
  queued_key_.resize(nodes);
  queued_.assign(nodes, 1);
  queue_.clear();
  queue_.reserve(2 * static_cast<std::size_t>(nodes));
  km_ = 0.0;
  key_start_ = start_;
  // Every node may end a way, so every node starts with a cost and waits in the queue.
  for (int node = 0; node < nodes; ++node) {
    rhs_[node] = ending(node);
    queued_key_[node] = key(node);
    queue_.push_back({queued_key_[node], node});
  }
  std::make_heap(queue_.begin(), queue_.end());
  changed_.clear();
  changed_edges_.clear();
  searching_ = true;
}

void DStarLite::push(int node)
{
  queued_key_[node] = key(node);
  queued_[node] = 1;
  queue_.push_back({queued_key_[node], node});
  std::push_heap(queue_.begin(), queue_.end());
}

void DStarLite::update(int node)
{
  double best = ending(node);
  Step steps[5];
  const int count = steps_from(node, steps);
  for (int i = 0; i < count; ++i) {
    const double weight = weight_[steps[i].node];
    if (weight < blocked &&
      !edge_blocked(node / rows_, node % rows_, steps[i].node / rows_, steps[i].node % rows_))
    {
      best = std::min(best, steps[i].length * weight + g_[steps[i].node]);
    }
  }
  rhs_[node] = best;
  queued_[node] = 0;
  if (g_[node] != rhs_[node]) {
    push(node);
  }
}

void DStarLite::drop_stale_entries()
{
  while (!queue_.empty()) {
    const auto & top = queue_.front();
    if (queued_[top.node] && top.key == queued_key_[top.node]) {
      return;
    }
    std::pop_heap(queue_.begin(), queue_.end());
    queue_.pop_back();
  }
}

void DStarLite::search()
{
  expansions_ = 0;
  // The search ends by itself. Should it ever fail to, it starts anew, which looks at every
  // node once at most.
  std::size_t taken = 0, limit = 100 * weight_.size() + 1000;
  for (;; ) {
    drop_stale_entries();
    if (queue_.empty() ||
      (!(queue_.front().key < key(start_)) && g_[start_] == rhs_[start_]))
    {
      return;
    }
    const Entry top = queue_.front();
    std::pop_heap(queue_.begin(), queue_.end());
    queue_.pop_back();
    const int node = top.node;
    queued_[node] = 0;
    Step steps[5];
    if (top.key < key(node)) {
      // The key is from before the start moved on. The node waits again with its new one.
      push(node);
    } else if (g_[node] > rhs_[node]) {
      // A cheaper way from the node was found. It is settled, and the nodes before it follow.
      g_[node] = rhs_[node];
      ++expansions_;
      const int count = steps_to(node, steps);
      for (int i = 0; i < count; ++i) {
        update(steps[i].node);
      }
    } else {
      // The way from the node got more expensive. Its cost and the ones built on it are
      // worked out again.
      g_[node] = unknown;
      ++expansions_;
      update(node);
      const int count = steps_to(node, steps);
      for (int i = 0; i < count; ++i) {
        update(steps[i].node);
      }
    }
    if (++taken > limit) {
      start_search();
      taken = 0;
      limit = std::numeric_limits<std::size_t>::max();
    }
  }
}

void DStarLite::trace()
{
  way_.clear();
  int node = start_;
  // The cost falls with every step, so the way ends. The count is a second guard.
  for (std::size_t count = 0; count < weight_.size(); ++count) {
    way_.push_back({node / rows_, node % rows_});
    double best = ending(node);
    int next = -1;
    Step steps[5];
    const int options = steps_from(node, steps);
    for (int i = 0; i < options; ++i) {
      const double weight = weight_[steps[i].node];
      if (weight < blocked &&
        !edge_blocked(node / rows_, node % rows_, steps[i].node / rows_, steps[i].node % rows_) &&
        steps[i].length * weight + g_[steps[i].node] < best)
      {
        best = steps[i].length * weight + g_[steps[i].node];
        next = steps[i].node;
      }
    }
    if (next < 0) {
      return;
    }
    node = next;
  }
}

bool DStarLite::plan(int column, int row)
{
  way_.clear();
  expansions_ = 0;
  if (empty() || column < 0 || column >= columns_ || row < 0 || row >= rows_) {
    return false;
  }
  start_ = index(column, row);
  if (!searching_ || column < key_start_ / rows_) {
    start_search();
  } else {
    if (start_ != key_start_) {
      // The keys in the queue were made for the start before. They stay valid, as lower
      // bounds, when every new key is raised by the estimate between the two starts.
      km_ += estimate(key_start_, start_);
      key_start_ = start_;
    }
    // A new weight changes the steps that enter the node, from the nodes before it.
    Step steps[5];
    for (const int node : changed_) {
      const int count = steps_to(node, steps);
      for (int i = 0; i < count; ++i) {
        update(steps[i].node);
      }
    }
    for (const int node : changed_edges_) {
      update(node);
    }
    changed_.clear();
    changed_edges_.clear();
    if (queue_.size() > 8 * weight_.size() + 64) {
      // Too many entries that no longer count. The queue is rebuilt from the waiting nodes.
      queue_.clear();
      for (int node = 0; node < static_cast<int>(weight_.size()); ++node) {
        if (queued_[node]) {
          queue_.push_back({queued_key_[node], node});
        }
      }
      std::make_heap(queue_.begin(), queue_.end());
    }
  }
  search();
  trace();
  return true;
}

bool DStarLite::arrives() const
{
  return !way_.empty() && g_[start_] < short_cost;
}

double DStarLite::cost() const
{
  return way_.empty() ? unknown : g_[start_];
}
}  // namespace mppi_unicycle
