#ifndef NAV2_DYNAMIC_FOOTPRINT__GEOMETRY_HPP_
#define NAV2_DYNAMIC_FOOTPRINT__GEOMETRY_HPP_

#include <cstddef>
#include <memory>
#include <vector>

namespace nav2_dynamic_footprint
{
struct Point
{
  double x;
  double y;
};

// Returns a counterclockwise hull without a repeated closing point.
// Snaps coordinates to 1 nm. Rejects non-finite coordinates and degenerate polygons.
std::vector<Point> convex_hull(std::vector<Point> points);
// Reuse storage; snaps, sorts and deduplicates points in place. Input and output must not alias.
void convex_hull(std::vector<Point> & points, std::vector<Point> & hull);

// Keep disconnected components and holes until moving elements have been added.
struct PreparedUnion;
std::shared_ptr<const PreparedUnion> prepare_union(
  const std::vector<Point> & points, const std::vector<std::size_t> & element_ends, double padding);
std::vector<Point> concave_outline(
  const std::vector<Point> & points, const std::vector<std::size_t> & element_ends, double padding,
  const PreparedUnion * fixed);

// Union the padded convex projections of the individual collision elements.
// Each end is an exclusive index in points. An empty result requests a global convex fallback.
std::vector<Point> concave_outline(
  const std::vector<Point> & points, const std::vector<std::size_t> & element_ends, double padding);

// Offset a strictly convex counterclockwise polygon outwards in metres.
// Adjacent offset edges meet at conservative mitered corners. Padding must be finite and >= 0.
std::vector<Point> pad_convex_polygon(const std::vector<Point> & polygon, double padding);
// Reuse output storage. Input and output must not alias.
void pad_convex_polygon(
  const std::vector<Point> & polygon, double padding, std::vector<Point> & padded);
}  // namespace nav2_dynamic_footprint
#endif  // NAV2_DYNAMIC_FOOTPRINT__GEOMETRY_HPP_
