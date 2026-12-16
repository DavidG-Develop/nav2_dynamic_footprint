#include "nav2_dynamic_footprint/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace nav2_dynamic_footprint
{
namespace
{
double cross(const Point & a, const Point & b, const Point & c)
{
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}
}  // namespace

std::vector<Point> convex_hull(std::vector<Point> points)
{
  std::vector<Point> hull;
  convex_hull(points, hull);
  return hull;
}

void convex_hull(std::vector<Point> & points, std::vector<Point> & hull)
{
  if (&points == &hull) {
    throw std::invalid_argument("Hull input and output must not alias");
  }
  for (auto & p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      throw std::invalid_argument("Non-finite footprint coordinate");
    }
    // Snap to 1 nm. Rounding can split a shared corner into an edge with a meaningless direction.
    p = {std::round(p.x * 1e9) / 1e9, std::round(p.y * 1e9) / 1e9};
  }
  std::sort(
    points.begin(), points.end(), [](const Point & a, const Point & b) {
      return a.x < b.x || (a.x == b.x && a.y < b.y);
    });
  points.erase(
    std::unique(
      points.begin(), points.end(), [](const Point & a, const Point & b) {
        return a.x == b.x && a.y == b.y;
      }), points.end());
  hull.clear();
  for (const auto & p : points) {
    while (hull.size() >= 2 && cross(hull[hull.size() - 2], hull.back(), p) <= 0.0) {
      hull.pop_back();
    }
    hull.push_back(p);
  }
  const auto lower_size = hull.size();
  for (auto it = points.rbegin() + (points.empty() ? 0 : 1); it != points.rend(); ++it) {
    while (hull.size() > lower_size && cross(hull[hull.size() - 2], hull.back(), *it) <= 0.0) {
      hull.pop_back();
    }
    hull.push_back(*it);
  }
  if (!hull.empty()) {
    hull.pop_back();
  }
  if (hull.size() < 3) {
    throw std::invalid_argument("Footprint must have nonzero area");
  }
}

std::vector<Point> pad_convex_polygon(const std::vector<Point> & polygon, double padding)
{
  std::vector<Point> padded;
  pad_convex_polygon(polygon, padding, padded);
  return padded;
}

void pad_convex_polygon(
  const std::vector<Point> & polygon, double padding, std::vector<Point> & padded)
{
  if (&polygon == &padded) {
    throw std::invalid_argument("Padding input and output must not alias");
  }
  if (!std::isfinite(padding) || padding < 0.0 || polygon.size() < 3) {
    throw std::invalid_argument("Padding must be finite and nonnegative; polygon needs 3 vertices");
  }
  for (const auto & point : polygon) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      throw std::invalid_argument("Non-finite footprint coordinate");
    }
  }
  padded.clear();
  padded.reserve(polygon.size());
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto & previous = polygon[(i + polygon.size() - 1) % polygon.size()];
    const auto & point = polygon[i];
    const auto & next = polygon[(i + 1) % polygon.size()];
    // Use the hull's orientation test before normalization can round a shallow turn to zero.
    const double orientation = cross(previous, point, next);
    if (!std::isfinite(orientation) || orientation <= 0.0) {
      throw std::invalid_argument("Padding requires a strictly convex counterclockwise polygon");
    }
    const double incoming_length = std::hypot(point.x - previous.x, point.y - previous.y);
    const double outgoing_length = std::hypot(next.x - point.x, next.y - point.y);
    const Point incoming{
      (point.x - previous.x) / incoming_length, (point.y - previous.y) / incoming_length};
    const Point outgoing{
      (next.x - point.x) / outgoing_length, (next.y - point.y) / outgoing_length};
    const double turn = incoming.x * outgoing.y - incoming.y * outgoing.x;
    const double dot = incoming.x * outgoing.x + incoming.y * outgoing.y;
    // Only the sharp-corner formula divides by the normalized turn.
    if (dot < 0.0 && !(turn > 0.0)) {
      throw std::invalid_argument("Cannot resolve sharp corner for padding");
    }
    // Intersect adjacent outward-offset lines. Avoid cancellation at shallow or sharp turns.
    const Point offset = dot >= 0.0 ?
      Point{(incoming.y + outgoing.y) / (1.0 + dot),
      -(incoming.x + outgoing.x) / (1.0 + dot)} :
    Point{(incoming.x - outgoing.x) / turn, (incoming.y - outgoing.y) / turn};
    const Point result{point.x + padding * offset.x, point.y + padding * offset.y};
    if (!std::isfinite(result.x) || !std::isfinite(result.y)) {
      throw std::invalid_argument("Padded footprint coordinate overflow");
    }
    padded.push_back(result);
  }
}
}  // namespace nav2_dynamic_footprint
