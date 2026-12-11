#ifndef NAV2_DYNAMIC_FOOTPRINT__GEOMETRY_HPP_
#define NAV2_DYNAMIC_FOOTPRINT__GEOMETRY_HPP_

#include <vector>

namespace nav2_dynamic_footprint
{
struct Point
{
  double x;
  double y;
};

// Returns a counterclockwise hull without a repeated closing point.
// Rejects non-finite coordinates and degenerate polygons.
std::vector<Point> convex_hull(std::vector<Point> points);
// Reuse storage; sorts and deduplicates points in place. Input and output must not alias.
void convex_hull(std::vector<Point> & points, std::vector<Point> & hull);

// Offset a strictly convex counterclockwise polygon outwards in metres.
// Adjacent offset edges meet at conservative mitered corners. Padding must be finite and >= 0.
std::vector<Point> pad_convex_polygon(const std::vector<Point> & polygon, double padding);
// Reuse output storage. Input and output must not alias.
void pad_convex_polygon(
  const std::vector<Point> & polygon, double padding, std::vector<Point> & padded);
}  // namespace nav2_dynamic_footprint
#endif  // NAV2_DYNAMIC_FOOTPRINT__GEOMETRY_HPP_
