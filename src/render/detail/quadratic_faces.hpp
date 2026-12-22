#pragma once

// Feature 028 (design §5.6; REQ-028-20, 23): the faces of quadratic elements
// drawn subdivided, so that the colours follow the quadratic field, the
// deformed shape follows the middle nodes and the faces and edges of an
// imported mesh with middle nodes off the chords show curved. Private to the
// render module.

#include <fem/core/element_type.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <span>
#include <vector>

namespace fem::render::detail {

// Up to this many quadratic faces a scene subdivides them at level 4, above
// it at level 2 (REQ-028-23: ~1.6 million triangles at most at level 4).
inline constexpr std::size_t kMaxFineQuadraticFaces = 250'000;

// A face of a quadratic element (Tri6, Quad8, Quad9) as level x level small
// triangles (two per small quadrilateral of a Quad8 or Quad9).
struct FaceSubdivision
{
    core::ElementType type = core::ElementType::Tri6;
    int level = 2;
    int nodeCount = 0; // of the face type
    // The sub-vertices: their reference coordinates (Tri6: u, v; Quad8 and
    // Quad9: in [-1, 1]^2) and the shape functions of the face type at each,
    // nodeCount per sub-vertex. At level 2 the sub-vertices are exactly the
    // nodes of the face (plus the centre of a Quad8).
    std::vector<Eigen::Vector2d> xi;
    std::vector<double> weights;
    // Three sub-vertices per small triangle, turning as the face does.
    std::vector<std::array<int, 3>> triangles;
    // The sub-vertices along the sides, from vertex 0 round the face
    // (sides x level, the closing one not repeated).
    std::vector<int> outline;
    // Per node of the face, its sub-vertex; per sub-vertex, its node or -1.
    std::vector<int> nodeVertices;
    std::vector<int> vertexNodes;

    [[nodiscard]] std::size_t vertexCount() const noexcept { return xi.size(); }
    [[nodiscard]] std::span<const double> weightsOf(std::size_t vertex) const noexcept
    {
        return std::span<const double>(weights).subspan(
            vertex * static_cast<std::size_t>(nodeCount), static_cast<std::size_t>(nodeCount));
    }
};

// Whether `type` is a face that is subdivided (Tri6, Quad8, Quad9).
[[nodiscard]] bool isQuadraticFace(core::ElementType type) noexcept;

// The subdivision of a face type at level 2 or 4 (any other level is taken
// as 2). The tables are built once; the reference stays valid.
[[nodiscard]] const FaceSubdivision& faceSubdivision(core::ElementType faceType, int level);

// REQ-028-23: 4 up to kMaxFineQuadraticFaces quadratic faces, else 2.
[[nodiscard]] int subdivisionLevel(std::size_t quadraticFaces) noexcept;

// Sub-vertex `vertex` of `sub` from per-node points (or vectors) of the face,
// in the face's local node order: sum of N_i p_i.
template <typename Point>
[[nodiscard]] Point blend(const FaceSubdivision& sub, std::size_t vertex,
                          std::span<const Point> nodes)
{
    const auto w = sub.weightsOf(vertex);
    Point sum = Point::Zero();
    for (std::size_t i = 0; i < w.size(); ++i) {
        if (w[i] != 0.0) {
            sum += static_cast<typename Point::Scalar>(w[i]) * nodes[i];
        }
    }
    return sum;
}

// Points of a side of a quadratic edge from `a` to `b` with middle `mid`,
// at `level` + 1 evenly spaced parameters (the ends included): the Line3
// through the three, the same curve the faces show along their sides.
template <typename Point>
[[nodiscard]] Point edgePoint(const Point& a, const Point& mid, const Point& b, int k, int level)
{
    using Scalar = typename Point::Scalar;
    const double t = -1.0 + 2.0 * static_cast<double>(k) / static_cast<double>(level);
    const auto na = static_cast<Scalar>(0.5 * t * (t - 1.0));
    const auto nb = static_cast<Scalar>(0.5 * t * (t + 1.0));
    const auto nm = static_cast<Scalar>(1.0 - t * t);
    return Point(na * a + nb * b + nm * mid);
}

} // namespace fem::render::detail
