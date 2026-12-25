#include <gtest/gtest.h>
#include <sys/resource.h>

#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>

#include "nav2_dynamic_footprint/geometry.hpp"
#include "nav2_dynamic_footprint/mesh_geometry.hpp"

using nav2_dynamic_footprint::MeshVertex;
using nav2_dynamic_footprint::reduce_mesh_vertices;

namespace
{
std::vector<MeshVertex> dense_box()
{
  std::vector<MeshVertex> vertices;
  for (const double x : {-1.0, 1.0}) {
    for (const double y : {-2.0, 2.0}) {
      for (const double z : {-3.0, 3.0}) {
        vertices.push_back({x, y, z});
      }
    }
  }
  std::mt19937 generator(42);
  std::uniform_real_distribution<double> coordinate(-0.9, 0.9);
  for (size_t i = 0; i < 1000; ++i) {
    const double x = coordinate(generator), y = coordinate(generator), z = coordinate(generator);
    vertices.push_back({x, 2 * y, 3 * z});
  }
  return vertices;
}
}  // namespace

// Remove interior vertices while preserving projected hulls over arbitrary 3D orientations.
TEST(MeshGeometry, ReductionPreservesRotatedScaledAndTranslatedFootprints)
{
  const auto original = dense_box();
  const auto reduced = reduce_mesh_vertices(original);
  ASSERT_EQ(reduced.size(), 8u);
  std::mt19937 generator(123);
  std::uniform_real_distribution<double> angle(-3.14, 3.14);
  for (size_t i = 0; i < 200; ++i) {
    const double roll = angle(generator), pitch = angle(generator), yaw = angle(generator);
    const double cr = std::cos(roll), sr = std::sin(roll);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    const auto project = [&](const std::vector<MeshVertex> & vertices) {
        std::vector<nav2_dynamic_footprint::Point> points;
        for (const auto & vertex : vertices) {
          // Nonuniform scale including reflection, followed by roll, pitch, yaw and translation.
          const double x = -2 * vertex[0], y = 0.3 * vertex[1], z = 4 * vertex[2];
          const double ry = cr * y - sr * z, rz = sr * y + cr * z;
          const double px = cp * x + sp * rz;
          points.push_back({cy * px - sy * ry + 2, sy * px + cy * ry - 3});
        }
        return nav2_dynamic_footprint::convex_hull(std::move(points));
      };
    const auto expected = project(original), actual = project(reduced);
    ASSERT_EQ(actual.size(), expected.size());
    for (size_t j = 0; j < actual.size(); ++j) {
      EXPECT_DOUBLE_EQ(actual[j].x, expected[j].x);
      EXPECT_DOUBLE_EQ(actual[j].y, expected[j].y);
    }
  }
}

// Retain near-facet vertices so numerical coplanarity cannot silently remove small protrusions.
TEST(MeshGeometry, RetainsNumericallyCoplanarPoints)
{
  auto vertices = dense_box();
  vertices.push_back({1.0 + 1e-14, 0.0, 0.0});
  const auto reduced = reduce_mesh_vertices(vertices);
  bool retained = false;
  for (const auto & vertex : reduced) {
    retained = retained || vertex == vertices.back();
  }
  EXPECT_TRUE(retained);
}

// Keep flat, collinear, repeated, and very small point sets unchanged if 3D reduction fails.
TEST(MeshGeometry, DegenerateMeshesFallBackWithoutLosingVertices)
{
  for (const auto & vertices : std::vector<std::vector<MeshVertex>>{
    {}, {{0, 0, 0}}, {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}},
    {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0.5, 0.5, 0}},
    {{0, 0, 0}, {1, 1, 1}, {2, 2, 2}, {3, 3, 3}, {4, 4, 4}},
    std::vector<MeshVertex>(10, {1, 2, 3})})
  {
    std::string warning;
    EXPECT_EQ(reduce_mesh_vertices(vertices, &warning), vertices);
    // Flat meshes are valid; only a mesh collapsed to one point is suspicious.
    const bool collapsed = vertices.size() == 10;
    EXPECT_EQ(warning.empty(), !collapsed) << warning;
  }
}

// Reject invalid coordinates before passing data to Qhull, even for small meshes.
TEST(MeshGeometry, NonFiniteCoordinatesAreRejected)
{
  for (const double coordinate : {std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    EXPECT_THROW(reduce_mesh_vertices({{coordinate, 0, 0}}), std::invalid_argument);
    auto vertices = dense_box();
    vertices.back()[2] = coordinate;
    EXPECT_THROW(reduce_mesh_vertices(vertices), std::invalid_argument);
  }
}

// Without a temporary file the mesh must stay usable and the caller must learn why.
TEST(MeshGeometry, ReductionWarnsWithoutTemporaryFile)
{
  const auto original = dense_box();
  rlimit limit;
  ASSERT_EQ(getrlimit(RLIMIT_NOFILE, &limit), 0);
  const rlimit no_new_files{0, limit.rlim_max};
  ASSERT_EQ(setrlimit(RLIMIT_NOFILE, &no_new_files), 0);
  std::string warning;
  const auto vertices = reduce_mesh_vertices(original, &warning);
  ASSERT_EQ(setrlimit(RLIMIT_NOFILE, &limit), 0);
  EXPECT_EQ(vertices, original);
  EXPECT_NE(warning.find("temporary file"), std::string::npos) << warning;
}
