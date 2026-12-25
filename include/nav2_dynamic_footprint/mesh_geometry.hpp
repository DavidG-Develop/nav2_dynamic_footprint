#ifndef NAV2_DYNAMIC_FOOTPRINT__MESH_GEOMETRY_HPP_
#define NAV2_DYNAMIC_FOOTPRINT__MESH_GEOMETRY_HPP_

#include <array>
#include <string>
#include <vector>

namespace nav2_dynamic_footprint
{
using MeshVertex = std::array<double, 3>;

// Keep original hull vertices and numerically coplanar points, without moving coordinates.
// Degenerate inputs and Qhull failures retain all vertices; non-finite inputs are rejected.
// If an error prevented the reduction, the optional warning is set to the reason.
std::vector<MeshVertex> reduce_mesh_vertices(
  std::vector<MeshVertex> vertices, std::string * warning = nullptr);
}  // namespace nav2_dynamic_footprint
#endif  // NAV2_DYNAMIC_FOOTPRINT__MESH_GEOMETRY_HPP_
