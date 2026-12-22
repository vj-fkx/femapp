#pragma once

// Feature 028 (design §5.5): the linear 2D and 3D elements of a mesh made
// quadratic, with one node in the middle of every edge.

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <stop_token>

namespace fem::mesher::detail {

struct ElevationReport
{
    std::int32_t midNodes = 0; // the nodes added
    bool cancelled = false;    // stopped: the mesh and the map did not change
};

// The quadratic type a linear 2D or 3D type becomes (Tri3 Tri6, Quad4 Quad8,
// Tet4 Tet10, Hex8 Hex20, Wedge6 Wedge15, Pyramid5 Pyramid13); none for the
// others.
[[nodiscard]] std::optional<core::ElementType> elevatedType(core::ElementType type) noexcept;

// The edges of a linear type as pairs of its local vertices, in the order of
// the mid-edge nodes of elevatedType(type) (Gmsh's): edge k gives node
// vertexCount + k. Empty for a type without an elevatedType.
[[nodiscard]] std::span<const std::array<std::uint8_t, 2>>
elevationEdges(core::ElementType type) noexcept;

// REQ-028-14 to 16: a node at the straight middle of every edge of the 2D
// and 3D linear elements, one per edge, shared by every element that has the
// edge, after the nodes there were (none renumbered); those elements become
// their elevatedType, with the nodes in Gmsh's order. Line2, Point1 and the
// groups stay. The map follows: the NodeOrigin of a new node holds the
// entities common to both ends of its edge (no vertex); its borders, the
// BorderOrigin common to both ends whose region has exactly one 2D element
// with the edge (an edge inside a region never becomes a border). The faces
// of the solids and of the surfaces point at elements, which keep their
// indices (also in a mesh with quadratic elements already). `threads` 0 is all cores (NFR-028-04:
// besides them, up to three threads of its own grow the map and copy nodes). When `stop`
// is requested, nothing changes and the report says it was cancelled.
[[nodiscard]] ElevationReport elevateToQuadratic(core::Mesh& mesh, LineMeshMap& map,
                                                 const std::stop_token& stop, int threads);

} // namespace fem::mesher::detail
