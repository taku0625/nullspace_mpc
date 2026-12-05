#pragma once

#include <vector>

namespace mppi_unicycle
{
struct Point2
{
  double x{}, y{};
};

using Polygon = std::vector<Point2>;

// Map-fixed forbidden polygons. Every circle of the body must remain outside them, including
// their boundaries. Once configured, the queries are const and can run on the rollout threads.
class NoDriveAreas
{
public:
  // Throws invalid_argument for a nonfinite, degenerate or self-intersecting polygon. A closing
  // copy of the first vertex is not stored: the last and first vertices are joined implicitly.
  void set(std::vector<Polygon> polygons);
  void set_footprint(std::vector<double> offsets, double radius);
  bool empty() const {return polygons_.empty();}

  bool collides(double x, double y, double yaw) const;
  // Checks the swept body between poses. Translation is checked continuously, including thin
  // polygons between endpoints. The shortest yaw change is swept conservatively, including the
  // sagitta of the body circles and of a circular base motion between the endpoints. Callers
  // must split a motion whose turn exceeds pi into shorter pieces.
  bool crosses(double ax, double ay, double ayaw, double bx, double by, double byaw) const;

private:
  struct Area
  {
    Polygon polygon;
    double min_x, min_y, max_x, max_y;
  };

  bool swept_circle(const Point2 & from, const Point2 & to, double radius) const;

  std::vector<Area> polygons_;
  std::vector<double> offsets_{0.0};
  double radius_{};
};
}  // namespace mppi_unicycle
