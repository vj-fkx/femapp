#pragma once

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace fem::core {

// A face of a solid element, by local vertex index, ordered so that its
// normal (right-hand rule) points out of the element. Gmsh vertex numbering.
struct LocalFace
{
    std::array<std::uint8_t, 4> vertices{};
    std::uint8_t vertexCount = 0; // 3 or 4
};

// Faces of the solid families (tetrahedron, hexahedron, wedge, pyramid);
// empty for the others.
[[nodiscard]] std::span<const LocalFace> elementFaces(ElementFamily family) noexcept;

// Feature 028 (design §5.1): the local nodes of face `face` of a 3D type in
// the order of the face's own type (Tri6, Quad8 or Quad9 for the quadratic
// types: the vertices of elementFaces(), the middles of its sides from vertex
// k to k + 1, then the centre of a Quad9), found in the reference element.
// The vertices only for the linear and the other types; empty for a face
// the type does not have.
[[nodiscard]] std::span<const std::uint8_t> localFaceNodes(ElementType type,
                                                           std::size_t face) noexcept;

// Whether the faces and edges of `type` carry their middle nodes (the
// quadratic types with shape functions: Tri6, Quad8, Quad9, Tet10, Hex20,
// Hex27, Wedge15, Wedge18, Pyramid13, Pyramid14).
[[nodiscard]] bool hasQuadraticFaces(ElementType type) noexcept;

struct SurfaceFace
{
    ElementIndex element = 0;
    std::array<NodeIndex, 4> nodes{}; // vertices only; nodes[3] unused for triangles
    std::uint8_t nodeCount = 0;       // 3 or 4
    std::uint8_t face = 0;            // faces3d: the local face of the element (025)
    // Feature 028 (REQ-028-20): the other nodes of a face of a quadratic
    // element, after the vertices in the local order of its type (Tri6,
    // Quad8, Quad9): the middles of the sides, then the centre of a Quad9.
    // midCount is 0 (linear), 3, 4 or 5.
    std::array<NodeIndex, 5> midNodes{};
    std::uint8_t midCount = 0;
};

// Tri3, Quad4, Tri6, Quad8 or Quad9.
[[nodiscard]] ElementType surfaceFaceType(const SurfaceFace& face) noexcept;
// Node k of the face in the local order of surfaceFaceType().
[[nodiscard]] inline NodeIndex surfaceFaceNode(const SurfaceFace& face, std::size_t k) noexcept
{
    return k < face.nodeCount ? face.nodes[k] : face.midNodes[k - face.nodeCount];
}

struct SurfaceEdge
{
    NodeIndex a = 0;
    NodeIndex b = 0;
    ElementIndex element = 0; // an element that owns the edge
    NodeIndex mid = -1;       // 028: the middle node of a quadratic edge, else -1
};

// What can be seen of a mesh, built from the vertices of its elements; the
// faces and edges of quadratic elements also carry their middle nodes
// (feature 028), the others are straight and planar.
struct MeshSurface
{
    std::vector<SurfaceFace> faces2d; // faces of the 2D elements, as given
    std::vector<SurfaceFace> faces3d; // faces owned by exactly one 3D element, outward
    std::vector<SurfaceEdge> edges2d; // unique edges of faces2d
    std::vector<SurfaceEdge> edges3d; // unique edges of faces3d
};

// REQ-004-09, REQ-004-10. With `include` (one flag per element), only the
// included elements count, so faces between an included and an excluded
// solid become outer faces (REQ-004-37).
[[nodiscard]] MeshSurface extractSurface(const Mesh& mesh,
                                         const std::vector<bool>* include = nullptr);

// Feature 025: a face of a 3D element by internal index.
struct FaceRef
{
    ElementIndex element = 0;
    std::uint8_t face = 0;

    friend bool operator==(const FaceRef&, const FaceRef&) = default;
};

// REQ-025-09, 10: the faces of the linear 3D elements of a mesh, found by
// their vertex nodes in any order. A face shared by two elements is inner;
// find() prefers an outer one.
class FaceIndex
{
public:
    explicit FaceIndex(const Mesh& mesh);
    ~FaceIndex();
    FaceIndex(const FaceIndex&) = delete;
    FaceIndex& operator=(const FaceIndex&) = delete;
    FaceIndex(FaceIndex&&) noexcept;
    FaceIndex& operator=(FaceIndex&&) noexcept;

    [[nodiscard]] std::optional<FaceRef> find(std::span<const NodeIndex> vertices) const;
    [[nodiscard]] bool isOuter(const FaceRef& face) const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

// The vertex nodes of a face (3 or 4).
[[nodiscard]] std::vector<NodeIndex> faceNodes(const Mesh& mesh, const FaceRef& face);

// REQ-025-09: the outer faces reached from `seeds` (outer faces of
// `surface`) across shared edges where the normals of the two faces differ
// by at most `maxAngle` radians; the seeds included, each face once.
[[nodiscard]] std::vector<FaceRef> growFaces(const Mesh& mesh, const MeshSurface& surface,
                                             std::span<const FaceRef> seeds, double maxAngle);

} // namespace fem::core
