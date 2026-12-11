#include "nav2_dynamic_footprint/mesh_geometry.hpp"

#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <stdexcept>

#include "libqhull_r/qhull_ra.h"

namespace nav2_dynamic_footprint
{
std::vector<MeshVertex> reduce_mesh_vertices(std::vector<MeshVertex> vertices)
{
  std::vector<double> coordinates;
  coordinates.reserve(vertices.size() * 3);
  for (const auto & vertex : vertices) {
    for (const double coordinate : vertex) {
      if (!std::isfinite(coordinate)) {
        throw std::invalid_argument("Collision mesh coordinates must be finite");
      }
      coordinates.push_back(coordinate);
    }
  }
  if (vertices.size() <= 4 || vertices.size() > static_cast<size_t>(
      std::numeric_limits<int>::max()))
  {
    return vertices;
  }
  const auto close_file = [](FILE * file) {std::fclose(file);};
  std::unique_ptr<FILE, decltype(close_file)> diagnostics(std::tmpfile(), close_file);
  if (!diagnostics) {
    return vertices;
  }
  struct Hull
  {
    qhT state;
    explicit Hull(FILE * errors) {qh_zero(&state, errors);}
    ~Hull()
    {
      qh_freeqhull(&state, !qh_ALL);
      int remaining_blocks = 0, remaining_bytes = 0;
      qh_memfreeshort(&state, &remaining_blocks, &remaining_bytes);
    }
  } hull(diagnostics.get());
  // Qc retains near-facet points that floating-point facet merging could otherwise omit.
  // Do not use QJ: joggling changes geometry. Flat/linear meshes instead fall back intact.
  char options[] = "qhull Qc";
  if (qh_new_qhull(
      &hull.state, 3, static_cast<int>(vertices.size()), coordinates.data(), false,
      options, nullptr, diagnostics.get()) != qh_ERRnone)
  {
    return vertices;
  }
  std::vector<bool> keep(vertices.size(), false);
  for (auto * vertex = hull.state.vertex_list; vertex && vertex->next; vertex = vertex->next) {
    keep.at(qh_pointid(&hull.state, vertex->point)) = true;
  }
  for (auto * facet = hull.state.facet_list; facet && facet->next; facet = facet->next) {
    pointT * point;
    pointT ** pointp;
    FOREACHpoint_(facet->coplanarset) {
      keep.at(qh_pointid(&hull.state, point)) = true;
    }
  }
  std::vector<MeshVertex> reduced;
  reduced.reserve(hull.state.num_vertices);
  for (size_t i = 0; i < vertices.size(); ++i) {
    if (keep[i]) {
      reduced.push_back(vertices[i]);
    }
  }
  if (reduced.size() >= 4 && reduced.size() < vertices.size()) {
    return reduced;
  }
  return vertices;
}
}  // namespace nav2_dynamic_footprint
