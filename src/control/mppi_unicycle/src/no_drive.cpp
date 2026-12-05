#include "mppi_unicycle/no_drive.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace mppi_unicycle
{
namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr double tolerance = 1e-10;

long double cross(const Point2 & a, const Point2 & b, const Point2 & c)
{
  return (static_cast<long double>(b.x) - a.x) * (static_cast<long double>(c.y) - a.y) -
         (static_cast<long double>(b.y) - a.y) * (static_cast<long double>(c.x) - a.x);
}

bool on_segment(const Point2 & p, const Point2 & a, const Point2 & b)
{
  const double length = std::hypot(b.x - a.x, b.y - a.y);
  return std::abs(cross(a, b, p)) <= tolerance * std::max(1.0, length) &&
         p.x >= std::min(a.x, b.x) - tolerance && p.x <= std::max(a.x, b.x) + tolerance &&
         p.y >= std::min(a.y, b.y) - tolerance && p.y <= std::max(a.y, b.y) + tolerance;
}

bool intersects(const Point2 & a, const Point2 & b, const Point2 & c, const Point2 & d)
{
  const auto abc = cross(a, b, c), abd = cross(a, b, d);
  const auto cda = cross(c, d, a), cdb = cross(c, d, b);
  if (((abc > 0.0 && abd < 0.0) || (abc < 0.0 && abd > 0.0)) &&
    ((cda > 0.0 && cdb < 0.0) || (cda < 0.0 && cdb > 0.0)))
  {
    return true;
  }
  return on_segment(a, c, d) || on_segment(b, c, d) ||
         on_segment(c, a, b) || on_segment(d, a, b);
}

double point_distance(const Point2 & p, const Point2 & a, const Point2 & b)
{
  const long double dx = static_cast<long double>(b.x) - a.x;
  const long double dy = static_cast<long double>(b.y) - a.y;
  const long double squared = dx * dx + dy * dy;
  const long double ratio = squared > 0.0 ? std::clamp(
    ((static_cast<long double>(p.x) - a.x) * dx +
    (static_cast<long double>(p.y) - a.y) * dy) / squared, 0.0L, 1.0L) : 0.0L;
  return static_cast<double>(std::hypot(
      static_cast<long double>(p.x) - a.x - ratio * dx,
      static_cast<long double>(p.y) - a.y - ratio * dy));
}

bool inside(const Point2 & point, const Polygon & polygon)
{
  bool contained = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const auto & a = polygon[j];
    const auto & b = polygon[i];
    if (on_segment(point, a, b)) {
      return true;
    }
    if ((a.y > point.y) != (b.y > point.y)) {
      const long double crossing = a.x +
        (static_cast<long double>(point.y) - a.y) *
        (static_cast<long double>(b.x) - a.x) / (static_cast<long double>(b.y) - a.y);
      if (point.x < crossing) {
        contained = !contained;
      }
    }
  }
  return contained;
}

void validate(const Polygon & polygon)
{
  if (polygon.size() < 3) {
    throw std::invalid_argument("A no-drive polygon needs at least three vertices");
  }
  for (const auto & vertex : polygon) {
    if (!std::isfinite(vertex.x) || !std::isfinite(vertex.y)) {
      throw std::invalid_argument("No-drive polygon vertices must be finite");
    }
  }
  long double area = 0.0;
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
    if (std::hypot(a.x - b.x, a.y - b.y) <= tolerance) {
      throw std::invalid_argument("A no-drive polygon must have distinct neighboring vertices");
    }
    // Work relative to the first vertex to preserve small polygons far from the origin.
    area += cross(polygon.front(), a, b);
    const auto & c = polygon[(i + 2) % polygon.size()];
    if (on_segment(c, a, b) || on_segment(a, b, c)) {
      throw std::invalid_argument("A no-drive polygon must not double back on an edge");
    }
    for (std::size_t j = i + 1; j < polygon.size(); ++j) {
      if (j == i + 1 || (i == 0 && j + 1 == polygon.size())) {
        continue;
      }
      if (intersects(a, b, polygon[j], polygon[(j + 1) % polygon.size()])) {
        throw std::invalid_argument("A no-drive polygon must not intersect itself");
      }
    }
  }
  if (std::abs(area) <= tolerance) {
    throw std::invalid_argument("A no-drive polygon must enclose a nonzero area");
  }
}
}  // namespace

void NoDriveAreas::set(std::vector<Polygon> polygons)
{
  std::vector<Area> areas;
  areas.reserve(polygons.size());
  for (auto & polygon : polygons) {
    validate(polygon);
    Area area{std::move(polygon), 0.0, 0.0, 0.0, 0.0};
    area.min_x = area.max_x = area.polygon.front().x;
    area.min_y = area.max_y = area.polygon.front().y;
    for (const auto & p : area.polygon) {
      area.min_x = std::min(area.min_x, p.x);
      area.min_y = std::min(area.min_y, p.y);
      area.max_x = std::max(area.max_x, p.x);
      area.max_y = std::max(area.max_y, p.y);
    }
    areas.push_back(std::move(area));
  }
  polygons_ = std::move(areas);
}

void NoDriveAreas::set_footprint(std::vector<double> offsets, double radius)
{
  if (offsets.empty() || !std::isfinite(radius) || radius < 0.0 ||
    !std::all_of(offsets.begin(), offsets.end(), [](double offset) {return std::isfinite(offset);}))
  {
    throw std::invalid_argument("A no-drive footprint needs finite offsets and a nonnegative radius");
  }
  offsets_ = std::move(offsets);
  radius_ = radius;
}

bool NoDriveAreas::swept_circle(const Point2 & from, const Point2 & to, double radius) const
{
  const double clearance = radius + tolerance;
  for (const auto & area : polygons_) {
    if (std::max(from.x, to.x) + clearance < area.min_x ||
      std::min(from.x, to.x) - clearance > area.max_x ||
      std::max(from.y, to.y) + clearance < area.min_y ||
      std::min(from.y, to.y) - clearance > area.max_y)
    {
      continue;
    }
    if (inside(from, area.polygon) || inside(to, area.polygon)) {
      return true;
    }
    for (std::size_t i = 0; i < area.polygon.size(); ++i) {
      const auto & a = area.polygon[i];
      const auto & b = area.polygon[(i + 1) % area.polygon.size()];
      if (intersects(from, to, a, b) ||
        point_distance(from, a, b) <= clearance || point_distance(to, a, b) <= clearance ||
        point_distance(a, from, to) <= clearance || point_distance(b, from, to) <= clearance)
      {
        return true;
      }
    }
  }
  return false;
}

bool NoDriveAreas::collides(double x, double y, double yaw) const
{
  return crosses(x, y, yaw, x, y, yaw);
}

bool NoDriveAreas::crosses(
  double ax, double ay, double ayaw, double bx, double by, double byaw) const
{
  if (polygons_.empty()) {
    return false;
  }
  if (!std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(ayaw) ||
    !std::isfinite(bx) || !std::isfinite(by) || !std::isfinite(byaw))
  {
    return true;
  }
  const double turn = static_cast<double>(std::abs(std::remainder(
        static_cast<long double>(byaw) - ayaw, 2.0L * pi)));
  const double base_sagitta = 0.5 * std::hypot(bx - ax, by - ay) * std::tan(0.25 * turn);
  for (const double offset : offsets_) {
    const Point2 from{ax + offset * std::cos(ayaw), ay + offset * std::sin(ayaw)};
    const Point2 to{bx + offset * std::cos(byaw), by + offset * std::sin(byaw)};
    const double sagitta = std::abs(offset) * (1.0 - std::cos(0.5 * turn));
    const double radius = radius_ + sagitta + base_sagitta;
    if (!std::isfinite(from.x) || !std::isfinite(from.y) ||
      !std::isfinite(to.x) || !std::isfinite(to.y) || !std::isfinite(radius) ||
      swept_circle(from, to, radius))
    {
      return true;
    }
  }
  return false;
}
}  // namespace mppi_unicycle
