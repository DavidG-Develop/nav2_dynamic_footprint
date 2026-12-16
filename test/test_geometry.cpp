#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "nav2_dynamic_footprint/geometry.hpp"

// Build a counterclockwise hull containing only the outermost unique points.
TEST(Geometry, CounterclockwiseHullDiscardsDuplicatesAndInteriorPoints)
{
  const auto hull = nav2_dynamic_footprint::convex_hull(
    {{1, 1}, {0, 0}, {1, 0}, {0, 1}, {0.5, 0.5}, {0, 0}, {0.5, 0}});
  ASSERT_EQ(hull.size(), 4u);
  EXPECT_DOUBLE_EQ(hull[0].x, 0);
  EXPECT_DOUBLE_EQ(hull[0].y, 0);
  EXPECT_DOUBLE_EQ(hull[1].x, 1);
  EXPECT_DOUBLE_EQ(hull[1].y, 0);
  EXPECT_DOUBLE_EQ(hull[2].x, 1);
  EXPECT_DOUBLE_EQ(hull[2].y, 1);
  EXPECT_DOUBLE_EQ(hull[3].x, 0);
  EXPECT_DOUBLE_EQ(hull[3].y, 1);
}

// Reject point sets that cannot form a finite polygon with nonzero area.
TEST(Geometry, RejectsDegenerateAndNonFiniteInputs)
{
  using nav2_dynamic_footprint::convex_hull;
  EXPECT_THROW(convex_hull({}), std::invalid_argument);
  EXPECT_THROW(convex_hull({{0, 0}}), std::invalid_argument);
  EXPECT_THROW(convex_hull({{0, 0}, {1, 0}, {2, 0}}), std::invalid_argument);
  EXPECT_THROW(
    convex_hull({{0, 0}, {1, 0}, {0, std::numeric_limits<double>::infinity()}}),
    std::invalid_argument);
}

// Expand an offset rectangle by the requested margin and preserve zero-padding coordinates.
TEST(Geometry, PaddingExpandsOffsetRectangleAndZeroPreservesVertices)
{
  using namespace nav2_dynamic_footprint;
  const auto hull = convex_hull({{2, 3}, {4, 3}, {4, 4}, {2, 4}});
  const auto unchanged = pad_convex_polygon(hull, 0.0);
  const auto padded = pad_convex_polygon(hull, 0.1);
  ASSERT_EQ(padded.size(), hull.size());
  for (size_t i = 0; i < hull.size(); ++i) {
    EXPECT_DOUBLE_EQ(unchanged[i].x, hull[i].x);
    EXPECT_DOUBLE_EQ(unchanged[i].y, hull[i].y);
  }
  EXPECT_NEAR(padded[0].x, 1.9, 1e-12);
  EXPECT_NEAR(padded[0].y, 2.9, 1e-12);
  EXPECT_NEAR(padded[2].x, 4.1, 1e-12);
  EXPECT_NEAR(padded[2].y, 4.1, 1e-12);
}

// Check perpendicular padding distances on rotated, sharp, and nearly collinear edges.
TEST(Geometry, PaddingProvidesEdgeClearanceForRotatedAndAcutePolygons)
{
  using namespace nav2_dynamic_footprint;
  for (const auto & points : std::vector<std::vector<Point>>{
    {{0, 1}, {1, 0}, {0, -1}, {-1, 0}},
    {{0, 0}, {2, 0}, {0.01, 0.001}},
    {{0, 0}, {1, 0}, {2, 1e-10}, {2, 1}, {0, 1}}})
  {
    const auto hull = convex_hull(points);
    const auto padded = pad_convex_polygon(hull, 0.05);
    ASSERT_EQ(padded.size(), hull.size());
    for (size_t i = 0; i < hull.size(); ++i) {
      const auto & a = hull[i];
      const auto & b = hull[(i + 1) % hull.size()];
      const double length = std::hypot(b.x - a.x, b.y - a.y);
      for (const auto j : {i, (i + 1) % hull.size()}) {
        const double signed_distance =
          ((b.x - a.x) * (padded[j].y - a.y) -
          (b.y - a.y) * (padded[j].x - a.x)) / length;
        EXPECT_NEAR(signed_distance, -0.05, 1e-10);
      }
    }
  }
}

// Flush boxes can leave shallow hull corners whose normalized directions round to parallel.
TEST(Geometry, PaddingPreservesClearanceAcrossRotatedFlushBoxes)
{
  using namespace nav2_dynamic_footprint;
  for (const int count : {3, 50}) {
    for (int step = 0; step < 100; ++step) {
      SCOPED_TRACE(::testing::Message() << "boxes=" << count << " step=" << step);
      const double yaw = step * 2.0 * std::acos(-1.0) / 100.0;
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      std::vector<Point> points;
      for (int i = 0; i < count; ++i) {
        for (const double side : {-0.5, 0.5}) {
          const double x = (i + side - (count - 1) * 0.5) / count;
          for (const double y : {-0.5, 0.5}) {
            points.push_back({c * x - s * y, s * x + c * y});
          }
        }
      }
      const auto hull = convex_hull(points);
      const auto padded = pad_convex_polygon(hull, 0.05);
      ASSERT_EQ(padded.size(), hull.size());
      // In the original frame the four outer corners must reach the padded square.
      for (const double x : {-0.55, 0.55}) {
        for (const double y : {-0.55, 0.55}) {
          double distance = std::numeric_limits<double>::infinity();
          for (const auto & p : padded) {
            distance = std::min(distance, std::hypot(c * p.x + s * p.y - x, c * p.y - s * p.x - y));
          }
          EXPECT_LT(distance, 5e-9);  // Includes 1 nm snapping.
        }
      }
    }
  }
}

// Corners shared by two links differ only by rounding and must not add edges or block padding.
TEST(Geometry, PaddingMergesCornersSharedByStackedBoxes)
{
  using namespace nav2_dynamic_footprint;
  const double pi = std::acos(-1.0);
  for (int step = 0; step < 4000; ++step) {
    SCOPED_TRACE(::testing::Message() << "step=" << step);
    const double yaw = step * 2.0 * pi / 4000.0;
    std::vector<Point> points;
    // The upper box is mounted at 90 degrees with swapped sides, so both outlines coincide.
    for (const bool upper : {false, true}) {
      const double angle = upper ? yaw + pi / 2.0 : yaw;
      const double half_x = upper ? 0.2 : 0.3;
      const double half_y = upper ? 0.3 : 0.2;
      for (const double x : {-half_x, half_x}) {
        for (const double y : {-half_y, half_y}) {
          points.push_back(
            {0.1 + std::cos(angle) * x - std::sin(angle) * y,
              0.2 + std::sin(angle) * x + std::cos(angle) * y});
        }
      }
    }
    std::vector<Point> padded;
    ASSERT_NO_THROW(padded = pad_convex_polygon(convex_hull(points), 0.05));
    ASSERT_EQ(padded.size(), 4u);
    for (const auto & p : padded) {
      const double x = std::cos(yaw) * (p.x - 0.1) + std::sin(yaw) * (p.y - 0.2);
      const double y = std::cos(yaw) * (p.y - 0.2) - std::sin(yaw) * (p.x - 0.1);
      ASSERT_NEAR(std::abs(x), 0.35, 5e-9);
      ASSERT_NEAR(std::abs(y), 0.25, 5e-9);
    }
  }
}

// Reject invalid padding values and polygons that violate the padding preconditions.
TEST(Geometry, PaddingRejectsInvalidInputs)
{
  using namespace nav2_dynamic_footprint;
  const auto hull = convex_hull({{0, 0}, {1, 0}, {1, 1}, {0, 1}});
  for (const double padding : {-0.1, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    EXPECT_THROW(pad_convex_polygon(hull, padding), std::invalid_argument);
  }
  const std::vector<Point> dent{{0, 0}, {1, 1e-12}, {2, 0}, {2, 1}, {0, 1}};
  EXPECT_THROW(pad_convex_polygon(dent, 0.1), std::invalid_argument);
  EXPECT_THROW(pad_convex_polygon({}, 0.1), std::invalid_argument);
  EXPECT_THROW(pad_convex_polygon({{0, 0}, {0, 1}, {1, 0}}, 0.1), std::invalid_argument);
  EXPECT_THROW(pad_convex_polygon({{0, 0}, {1, 0}, {2, 0}}, 0.1), std::invalid_argument);
}

// Repeated calculations retain backing storage and discard all results from the previous call.
TEST(Geometry, ReusesBuffersWithoutRetainingOldGeometry)
{
  using namespace nav2_dynamic_footprint;
  std::vector<Point> points, hull, padded;
  points.reserve(16);
  hull.reserve(16);
  padded.reserve(16);
  const auto * point_storage = points.data();
  const auto * hull_storage = hull.data();
  const auto * padding_storage = padded.data();
  for (const double size : {1.0, 2.0, 0.5}) {
    points = {{0, 0}, {size, 0}, {size, size}, {0, size}, {size / 2, size / 2}};
    const auto expected = convex_hull(points);
    convex_hull(points, hull);
    ASSERT_EQ(hull.size(), expected.size());
    for (size_t i = 0; i < hull.size(); ++i) {
      EXPECT_DOUBLE_EQ(hull[i].x, expected[i].x);
      EXPECT_DOUBLE_EQ(hull[i].y, expected[i].y);
    }
    pad_convex_polygon(hull, 0.1, padded);
    ASSERT_EQ(padded.size(), 4u);
    EXPECT_NEAR(padded[2].x, size + 0.1, 1e-12);
    EXPECT_EQ(points.data(), point_storage);
    EXPECT_EQ(hull.data(), hull_storage);
    EXPECT_EQ(padded.data(), padding_storage);
  }
}

// Reject aliasing before mutating storage and allow a fresh calculation after invalid input.
TEST(Geometry, ReusableBuffersRejectAliasingAndRecoverAfterFailure)
{
  using namespace nav2_dynamic_footprint;
  std::vector<Point> points{{0, 0}, {1, 0}, {0, 1}}, hull;
  EXPECT_THROW(convex_hull(points, points), std::invalid_argument);
  EXPECT_THROW(pad_convex_polygon(points, 0.1, points), std::invalid_argument);
  std::vector<Point> empty;
  EXPECT_THROW(convex_hull(empty, hull), std::invalid_argument);
  convex_hull(points, hull);
  EXPECT_EQ(hull.size(), 3u);
  std::vector<Point> padded;
  EXPECT_THROW(pad_convex_polygon(hull, -1.0, padded), std::invalid_argument);
  pad_convex_polygon(hull, 0.1, padded);
  EXPECT_EQ(padded.size(), 3u);
}

namespace
{
double signed_area(const std::vector<nav2_dynamic_footprint::Point> & polygon)
{
  double area = 0.0;
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % polygon.size()];
    area += a.x * b.y - a.y * b.x;
  }
  return area / 2.0;
}
}  // namespace

// The base joins two separated arms. Padding shrinks the gap and a crossbar closes it.
TEST(Geometry, ConcaveOutlinePreservesOpenGapsAndFillsHoles)
{
  using namespace nav2_dynamic_footprint;
  std::vector<Point> points{
    {0, 0}, {1, 0}, {1, 3}, {0, 3},
    {2, 0}, {3, 0}, {3, 3}, {2, 3},
    {0, 0}, {3, 0}, {3, 1}, {0, 1}};
  const std::vector<std::size_t> ends{4, 8, 12};
  const auto outline = concave_outline(points, ends, 0.0);
  ASSERT_FALSE(outline.empty());
  EXPECT_TRUE(outline.front().x != outline.back().x || outline.front().y != outline.back().y);
  EXPECT_NEAR(signed_area(outline), 7.0, 1e-5);
  EXPECT_NEAR(signed_area(concave_outline(points, ends, 0.25)), 11.25, 1e-5);
  points.insert(points.end(), {{0, 2}, {3, 2}, {3, 3}, {0, 3}});
  const auto closed = concave_outline(points, {4, 8, 12, 16}, 0.0);
  EXPECT_NEAR(signed_area(closed), 9.0, 1e-5);
}

// Never silently drop a disconnected collision or an edge-on mesh.
TEST(Geometry, ConcaveOutlineRequestsFallbackForSeparateOrDegenerateElements)
{
  using namespace nav2_dynamic_footprint;
  const std::vector<Point> points{{0, 0}, {1, 0}, {0, 1}, {2, 0}, {3, 0}, {2, 1}};
  EXPECT_TRUE(concave_outline(points, {3, 6}, 0.0).empty());
  EXPECT_TRUE(concave_outline(points, {4, 6}, 0.0).empty());
  EXPECT_THROW(concave_outline(points, {3, 5}, 0.0), std::invalid_argument);
  EXPECT_THROW(concave_outline(points, {7, 6}, 0.0), std::invalid_argument);
  EXPECT_THROW(concave_outline(points, {3, 6}, -0.1), std::invalid_argument);
}

// A moving bridge can connect separate fixed pieces without modifying the cached union.
TEST(Geometry, PreparedUnionKeepsDisconnectedComponents)
{
  using namespace nav2_dynamic_footprint;
  const auto fixed = prepare_union(
    {{0, 0}, {1, 0}, {1, 3}, {0, 3}, {2, 0}, {3, 0}, {3, 3}, {2, 3}}, {4, 8}, 0.0);
  const std::vector<Point> bridge{{0, 0}, {3, 0}, {3, 1}, {0, 1}};
  const auto connected = concave_outline(bridge, {4}, 0.0, fixed.get());
  EXPECT_NEAR(signed_area(connected), 7.0, 1e-5);
  EXPECT_TRUE(concave_outline({}, {}, 0.0, fixed.get()).empty());
  const auto line = prepare_union({{0, 0}, {1, 0}}, {2}, 0.0);
  EXPECT_TRUE(concave_outline(bridge, {4}, 0.0, line.get()).empty());
}
