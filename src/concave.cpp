#include "nav2_dynamic_footprint/geometry.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include <boost/geometry/algorithms/is_valid.hpp>
#include <boost/geometry/algorithms/union.hpp>
#include <boost/geometry/geometries/multi_polygon.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>

namespace nav2_dynamic_footprint
{
namespace bg = boost::geometry;

using Polygon = bg::model::polygon<bg::model::d2::point_xy<double>, false, false>;
using MultiPolygon = bg::model::multi_polygon<Polygon>;

struct PreparedUnion
{
  MultiPolygon polygons;
};

static bool append_elements(
  MultiPolygon & merged, const std::vector<Point> & points,
  const std::vector<std::size_t> & element_ends, double padding)
{
  if (element_ends.empty() || element_ends.back() != points.size() ||
    !std::isfinite(padding) || padding < 0.0)
  {
    throw std::invalid_argument("Invalid collision ranges or padding");
  }
  std::vector<Point> element, hull, padded;
  std::size_t begin = 0;
  for (const auto end : element_ends) {
    if (end <= begin || end > points.size()) {
      throw std::invalid_argument("Invalid collision element boundary");
    }
    element.assign(points.begin() + begin, points.begin() + end);
    begin = end;
    try {
      convex_hull(element, hull);
      if (padding > 0.0) {
        pad_convex_polygon(hull, padding, padded);
      }
    } catch (const std::invalid_argument &) {
      // An edge-on mesh can project to a line. Include it in the global hull instead.
      return false;
    }
    Polygon part;
    const auto & boundary = padding > 0.0 ? padded : hull;
    part.outer().reserve(boundary.size());
    for (const auto & point : boundary) {
      part.outer().emplace_back(point.x, point.y);
    }
    if (merged.empty()) {
      merged.push_back(std::move(part));
      continue;
    }
    // A later element can connect components that are currently separate.
    MultiPolygon result;
    try {
      bg::union_(merged, part, result);
    } catch (const bg::exception &) {
      return false;
    }
    if (result.empty()) {
      return false;
    }
    merged = std::move(result);
  }
  return true;
}

std::shared_ptr<const PreparedUnion> prepare_union(
  const std::vector<Point> & points, const std::vector<std::size_t> & element_ends, double padding)
{
  auto fixed = std::make_shared<PreparedUnion>();
  if (!append_elements(fixed->polygons, points, element_ends, padding)) {
    // An empty prepared union requires convex fallback, even if moving parts are valid.
    fixed->polygons.clear();
  }
  return fixed;
}

std::vector<Point> concave_outline(
  const std::vector<Point> & points, const std::vector<std::size_t> & element_ends, double padding)
{
  return concave_outline(points, element_ends, padding, nullptr);
}

std::vector<Point> concave_outline(
  const std::vector<Point> & points, const std::vector<std::size_t> & element_ends, double padding,
  const PreparedUnion * fixed)
{
  MultiPolygon merged;
  if (fixed) {
    if (fixed->polygons.empty()) {
      return {};
    }
    merged = fixed->polygons;
  }
  if ((!fixed || !points.empty() || !element_ends.empty()) &&
    !append_elements(merged, points, element_ends, padding))
  {
    return {};
  }
  if (merged.size() != 1) {
    return {};
  }
  // Polygon messages have one outer ring. Validate after rounding to Point32 precision.
  auto & polygon = merged.front();
  polygon.inners().clear();
  auto & ring = polygon.outer();
  for (auto & point : ring) {
    point.x(static_cast<float>(point.x()));
    point.y(static_cast<float>(point.y()));
    if (!std::isfinite(point.x()) || !std::isfinite(point.y())) {
      return {};
    }
  }
  if (!bg::is_valid(polygon)) {
    return {};
  }
  std::vector<Point> outline;
  outline.reserve(ring.size());
  for (const auto & point : ring) {
    outline.push_back({point.x(), point.y()});
  }
  return outline;
}
}  // namespace nav2_dynamic_footprint
