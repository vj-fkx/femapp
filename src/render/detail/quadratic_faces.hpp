#pragma once

// Feature 028 (design §5.6; REQ-028-20, 23): the faces of quadratic elements
// drawn subdivided, so that the colours follow the quadratic field, the
// deformed shape follows the middle nodes and the faces and edges of an
// imported mesh with middle nodes off the chords show curved. Private to the
// render module. Feature 029 (design §5.7; REQ-029-14, 16): any level from 1
// to kMaxFaceLevel, and the sides of a face put on the polyline of their
// edge, so that neighbouring faces of different levels leave no gaps.

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <vector>

namespace fem::render::detail {

// Up to this many quadratic faces a scene subdivides them at level 4, above
// it at level 2 (REQ-028-23: ~1.6 million triangles at most at level 4).
inline constexpr std::size_t kMaxFineQuadraticFaces = 250'000;

// The most sub-vertices of a face: (kMaxFaceLevel + 1)^2 (a Quad8 or Quad9 at
// level 8).
inline constexpr std::size_t kMaxSubVertices = 81;

// A face of a quadratic element (Tri6, Quad8, Quad9) as level x level small
// triangles (two per small quadrilateral of a Quad8 or Quad9). Level 1: the
// triangles of the vertices only (one, or two split along 0-2).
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

// The subdivision of a face type at `level`, 1 to 8 (clamped). The tables are
// built once; the reference stays valid.
[[nodiscard]] const FaceSubdivision& faceSubdivision(core::ElementType faceType, int level);

// REQ-028-23: 4 up to kMaxFineQuadraticFaces quadratic faces, else 2 (028's
// fixed subdivision, kept for comparison in the benchmark).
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

// REQ-029-16: point `k` (0 to faceLevel) of a face side of `faceLevel`
// segments lying on the polyline of its edge, drawn at `edgeLevel` <=
// faceLevel. `lo` is the end of lower node index and k counts from it, so
// that every face using the edge computes the same numbers. Polyline point j
// is edgePoint(lo, mid, hi, j, edgeLevel) and is side point
// round(j faceLevel / edgeLevel); the side points between two of them are on
// the segment that joins them (linear interpolation).
template <typename Point>
[[nodiscard]] Point sidePoint(const Point& lo, const Point& mid, const Point& hi, int k,
                              int faceLevel, int edgeLevel)
{
    using Scalar = typename Point::Scalar;
    if (edgeLevel >= faceLevel) {
        return edgePoint(lo, mid, hi, k, faceLevel);
    }
    const auto sideIndex = [&](int j) {
        return ((2 * j * faceLevel) + edgeLevel) / (2 * edgeLevel);
    };
    int j = 0;
    while (j < edgeLevel && sideIndex(j + 1) <= k) {
        ++j;
    }
    const int at = sideIndex(j);
    if (at == k || j == edgeLevel) {
        return edgePoint(lo, mid, hi, j, edgeLevel);
    }
    const auto s = static_cast<Scalar>(static_cast<double>(k - at) /
                                       static_cast<double>(sideIndex(j + 1) - at));
    return Point((Scalar(1) - s) * edgePoint(lo, mid, hi, j, edgeLevel) +
                 s * edgePoint(lo, mid, hi, j + 1, edgeLevel));
}

// The vertices and sides of a face type: side s runs from vertex s to vertex
// s + 1 and its middle node is node sides + s.
[[nodiscard]] inline int faceSides(core::ElementType faceType) noexcept
{
    return faceType == core::ElementType::Tri6 ? 3 : 4;
}

// REQ-029-16: puts the sub-vertices inside the sides of a face (`sub`) on the
// polylines of their edges: `store(vertex, point)` for each, from the face's
// node values `nodes` (local order), whether side s runs from its higher
// node to its lower one (`reversed` bit s) and the level of each side's edge.
template <typename Point, typename Store>
void placeSides(const FaceSubdivision& sub, std::span<const Point> nodes, unsigned reversed,
                const std::array<int, 4>& edgeLevels, const Store& store)
{
    const int sides = faceSides(sub.type);
    const int n = sub.level;
    for (int s = 0; s < sides; ++s) {
        const bool back = ((reversed >> static_cast<unsigned>(s)) & 1U) != 0U;
        const auto a = static_cast<std::size_t>(s);
        const auto b = static_cast<std::size_t>((s + 1) % sides);
        const Point& lo = nodes[back ? b : a];
        const Point& hi = nodes[back ? a : b];
        const Point& mid = nodes[static_cast<std::size_t>(sides) + a];
        const int edgeLevel = std::min(edgeLevels.at(a), n);
        for (int k = 1; k < n; ++k) {
            store(sub.outline[(a * static_cast<std::size_t>(n)) + static_cast<std::size_t>(k)],
                  sidePoint(lo, mid, hi, back ? n - k : k, n, edgeLevel));
        }
    }
}

// Bit s set when side s of a face with vertex nodes `vertices` (global
// indices, local order) runs from its higher node to its lower one.
[[nodiscard]] inline unsigned reversedSides(std::span<const core::NodeIndex> vertices) noexcept
{
    unsigned bits = 0;
    const std::size_t sides = vertices.size();
    for (std::size_t s = 0; s < sides; ++s) {
        if (vertices[s] > vertices[(s + 1) % sides]) {
            bits |= 1U << s;
        }
    }
    return bits;
}

} // namespace fem::render::detail
