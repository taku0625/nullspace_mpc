#pragma once

#include <array>
#include <cstddef>
#include <limits>
#include <vector>

namespace mppi_unicycle
{
// D* Lite (S. Koenig and M. Likhachev, "D* Lite", AAAI 2002) on the lattice of a detour: the
// columns follow each other along the route, and the rows of a column lie across it.
//
// A way leads from a node to the next column, in its row or one row aside, or sideways to the
// next row of its column. It never leads back to an earlier column. A step costs its length
// times the weight of the node it enters, so the weight of the start does not count. A way
// arrives when it ends in the last column, and the cheapest way that arrives is searched.
// Where none arrives, the way leads to the farthest column it can reach, and is the cheapest
// one that does.
//
// The search runs from the last column back to the start and keeps the cost to arrive of the
// nodes it has looked at. After the weights of some nodes have changed, or the start has
// moved on, plan() repairs the costs these changes reach and leaves the others as they are.
class DStarLite
{
public:
  struct Node
  {
    int column{};
    int row{};
  };

  // Weight of a node that no way enters.
  static constexpr double blocked = std::numeric_limits<double>::infinity();

  // Lengths of a step to the next column in the same row, to the next column one row aside,
  // and to the next row of the same column.
  DStarLite(double ahead, double diagonal, double sideways);

  // Starts on a new lattice. Every node has the weight 1. With an end row the ways arrive
  // only at that row of the last column, otherwise at any row of it.
  void reset(int columns, int rows, int end_row = -1);
  // Forgets the lattice.
  void clear();
  bool empty() const {return weight_.empty();}
  int columns() const {return columns_;}
  int rows() const {return rows_;}

  // Sets the cost per length of entering a node: 1 or more, or blocked.
  void set_weight(int column, int row, double weight);
  double weight(int column, int row) const;
  // Blocks or opens a directed neighboring step, including a step between two free nodes.
  // Changing an edge repairs the search on the next plan(), as changing a weight does.
  void set_edge_blocked(int from_column, int from_row, int to_column, int to_row, bool blocked);
  bool edge_blocked(int from_column, int from_row, int to_column, int to_row) const;

  // Searches the cheapest way from a node. The start may move to any node that is not in an
  // earlier column than the start before; from an earlier column the search starts anew.
  // Returns false without a lattice or for a node outside of it.
  bool plan(int column, int row);
  // The nodes of the way of the last plan(), the start first.
  const std::vector<Node> & way() const {return way_;}
  // Whether that way arrives in the last column, and its cost. The cost of a way that does
  // not arrive includes the price of ending early, which is above the cost of any that does.
  bool arrives() const;
  double cost() const;
  // Nodes whose cost the last plan() worked out anew.
  std::size_t expansions() const {return expansions_;}

private:
  // Order in which the nodes are looked at: by the cost of the cheapest way from the start
  // through the node, as far as it is known, then by the cost from the node on.
  struct Key
  {
    double through, onward;
    bool operator<(const Key & other) const
    {
      return through < other.through || (through == other.through && onward < other.onward);
    }
    bool operator==(const Key & other) const
    {
      return through == other.through && onward == other.onward;
    }
  };

  struct Entry
  {
    Key key;
    int node;
    bool operator<(const Entry & other) const {return other.key < key;}  // Smallest key first.
  };

  struct Step
  {
    int node;
    double length;
  };

  int index(int column, int row) const {return column * rows_ + row;}
  int edge_slot(int from_column, int from_row, int to_column, int to_row) const;
  int steps_from(int node, Step * steps) const;  // Fills up to five steps, the preferred first.
  int steps_to(int node, Step * steps) const;
  double ending(int node) const;  // Cost of a way that ends at the node.
  double estimate(int from, int to) const;  // Least cost of a way between two nodes.
  Key key(int node) const;
  void start_search();
  void update(int node);
  void push(int node);
  void drop_stale_entries();
  void search();
  void trace();

  double ahead_, diagonal_, sideways_;
  int columns_{}, rows_{}, end_row_{-1};
  std::vector<double> weight_;
  std::vector<std::array<bool, 5>> blocked_edges_;
  // Cost to arrive from a node, named as in the paper. g is the cost as it was last settled.
  // rhs is the cost one step ahead of that: the cheapest step to a node after it plus the g
  // of that node. The two agree on a node that is up to date, and the others wait in the queue.
  std::vector<double> g_, rhs_;
  std::vector<Key> queued_key_;
  std::vector<char> queued_;
  std::vector<Entry> queue_;  // A heap. Entries of nodes that left it or got a new key stay.
  std::vector<int> changed_;  // Nodes with a new weight since the last plan().
  std::vector<int> changed_edges_;  // Sources with changed outgoing steps.
  double km_{};  // Sum of the estimates between the starts so far. It keeps old keys valid.
  int start_{-1}, key_start_{-1};  // The start, and the one the keys were last made for.
  bool searching_{};
  std::vector<Node> way_;
  std::size_t expansions_{};
};
}  // namespace mppi_unicycle
