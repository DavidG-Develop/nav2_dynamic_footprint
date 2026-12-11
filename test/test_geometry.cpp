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
