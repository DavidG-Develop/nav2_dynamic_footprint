#include <gtest/gtest.h>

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
