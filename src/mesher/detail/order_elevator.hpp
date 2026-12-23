#pragma once

// Feature 028 (design §5.5): the linear 2D and 3D elements of a mesh made
// quadratic, with one node in the middle of every edge; feature 029 (design
// §5.5): and, in the Lagrange family, one in every quadrilateral face and in
// every Quad9 and Hex27.

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <stop_token>

namespace fem::mesher::detail {

struct ElevationReport
{
    std::int32_t midNodes = 0;    // the mid-edge nodes added
    std::int32_t centreNodes = 0; // REQ-029-11: face and element centres (Lagrange)
    bool cancelled = false;       // stopped: the mesh and the map did not change
};

// The quadratic type a linear 2D or 3D type becomes; none for the others.
// Serendipity (028): Tri3 Tri6, Quad4 Quad8, Tet4 Tet10, Hex8 Hex20, Wedge6
// Wedge15, Pyramid5 Pyramid13. Lagrange (REQ-029-10): Quad4 Quad9, Hex8
// Hex27, Wedge6 Wedge18, Pyramid5 Pyramid14 (Tri and Tet as Serendipity).
[[nodiscard]] std::optional<core::ElementType> elevatedType(core::ElementType type,
                                                            geom::ElementFamily family) noexcept;

// The edges of a linear type as pairs of its local vertices, in the order of
// the mid-edge nodes of elevatedType(type) (Gmsh's): edge k gives node
// vertexCount + k. Empty for a type without an elevatedType.
[[nodiscard]] std::span<const std::array<std::uint8_t, 2>>
elevationEdges(core::ElementType type) noexcept;

// REQ-029-11: the quadrilateral faces of a linear 3D type as its local
// vertices, each in a cycle round the face, in the order of the face-centre
// nodes of its Lagrange type (Gmsh's): face k gives node vertexCount +
// edges + k. Empty for the other types (a Quad4's centre is its own).
[[nodiscard]] std::span<const std::array<std::uint8_t, 4>>
elevationFaces(core::ElementType type) noexcept;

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
// REQ-029-10, 11: with `family` Lagrange, also one node per unique
// quadrilateral face of the 3D elements (shared by the elements that have
// it), then one per Quad9 and per Hex27, after the mid-edge nodes, at the
// point the Serendipity element interpolates there (the face: -1/4 of its
// corners plus 1/2 of its mid nodes; the Hex27: -1/4 of the corners plus
// 1/4 of the mid nodes). The NodeOrigin of a face node holds the entities
// common to its four corners, that of a centre node its element's entity;
// both have no vertex and no border. The same nodes with any `threads`.
// A Lagrange elevation that would put a Serendipity block of the same shape
// before the elevated one (a Quad4 beside a Quad8) throws
// std::invalid_argument: its elements would change their indices.
[[nodiscard]] ElevationReport elevateToQuadratic(core::Mesh& mesh, LineMeshMap& map,
                                                 geom::ElementFamily family,
                                                 const std::stop_token& stop, int threads);

} // namespace fem::mesher::detail
