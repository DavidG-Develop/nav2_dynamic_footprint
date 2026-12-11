#ifndef NAV2_DYNAMIC_FOOTPRINT__MESH_GEOMETRY_HPP_
#define NAV2_DYNAMIC_FOOTPRINT__MESH_GEOMETRY_HPP_

#include <array>
#include <vector>

namespace nav2_dynamic_footprint
{
using MeshVertex = std::array<double, 3>;

// Keep original hull vertices and numerically coplanar points, without moving coordinates.
// Degenerate inputs and Qhull failures retain all vertices; non-finite inputs are rejected.
std::vector<MeshVertex> reduce_mesh_vertices(std::vector<MeshVertex> vertices);
}  // namespace nav2_dynamic_footprint
#endif  // NAV2_DYNAMIC_FOOTPRINT__MESH_GEOMETRY_HPP_
