#pragma once

// Feature 029 (design §5.7; REQ-029-14, 15, 16): the subdivision level of
// every quadratic face from its curvature, the level of every quadratic edge
// and the triangle budget. Private to the render module.

#include <fem/core/element_type.hpp>
#include <fem/core/mesh.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace fem::render::detail {

inline constexpr int kMaxFaceLevel = 8;
inline constexpr double kSagTolerance = 2e-3;             // of the face size
inline constexpr std::size_t kTriangleBudget = 3'000'000; // REQ-029-15

// A quadratic face (Tri6, Quad8 or Quad9) by its nodes in the local order of
// its type: the vertices, the middles of the sides (side s from vertex s to
// s + 1), the centre of a Quad9.
struct FaceNodes
{
    core::ElementType type = core::ElementType::Tri6;
    std::array<core::NodeIndex, 9> nodes{};
};

// The sag of a face relative to its size: the greatest distance of a higher
// order node to the linear (Tri6) or bilinear (Quad8, Quad9) interpolation of
// the vertices at that node's reference point, over the greatest chord
// between two vertices. `points` in the face's local node order. 0 for a
// degenerate face.
[[nodiscard]] double relativeSag(core::ElementType type,
                                 std::span<const Eigen::Vector3d> points) noexcept;

// REQ-029-14: clamp(ceil(sqrt(relativeSag / kSagTolerance)), 1, kMaxFaceLevel).
[[nodiscard]] int sagLevel(double relativeSag) noexcept;

// Triangles of a face of `type` at `level`: level^2, twice that for a
// quadrilateral.
[[nodiscard]] std::size_t triangleCost(core::ElementType type, int level) noexcept;

struct FaceLevels
{
    std::vector<std::uint8_t> face; // per face, 1..kMaxFaceLevel
    // Per node index: the level of the quadratic edge whose middle node it is
    // (the lowest of the faces using the edge, so that every face can put its
    // side on the edge's polyline; REQ-029-16), 0 for other nodes.
    std::vector<std::uint8_t> edge;

    // The level of the edge with middle node `mid`; 1 for an unknown one.
    [[nodiscard]] int edgeLevel(core::NodeIndex mid) const noexcept
    {
        const auto i = static_cast<std::size_t>(mid);
        return mid >= 0 && i < edge.size() && edge[i] != 0 ? edge[i] : 1;
    }
};

// REQ-029-14, 15: the level of every face from the sag of its higher-order
// nodes at `positions` (per node index), the greater with `deformed` when
// given (the deformed shape); not below `minLevel`. Then the budget: while
// the faces cost more than `budget` triangles, the faces of least relative
// sag (ties by index) drop to `minLevel`, in that order. Faces in parallel.
[[nodiscard]] FaceLevels adaptiveLevels(std::span<const FaceNodes> faces,
                                        std::span<const Eigen::Vector3f> positions,
                                        std::span<const Eigen::Vector3f> deformed = {},
                                        std::size_t budget = kTriangleBudget, int minLevel = 1);

// REQ-029-14 for the faces of a result (plane and solid scenes): `level` 1 to
// 8 fixes it, 0 takes adaptiveLevels at the undeformed positions and at the
// deformed shape with the factor it opens with (core::kAutoScaleFraction of
// the largest side of the faces' box over the largest displacement of their
// nodes), not below level 2 so that every node shows its value
// (REQ-028-20). Positions are taken from `origin`.
[[nodiscard]] FaceLevels resultLevels(std::span<const FaceNodes> faces, const core::Mesh& mesh,
                                      std::span<const Eigen::Vector3d> displacements,
                                      const Eigen::Vector3d& origin, int level);

// Every face and edge at `level` (028's fixed subdivision; tests and
// benchmarks); `nodeCount` sizes FaceLevels::edge.
[[nodiscard]] FaceLevels fixedLevels(std::span<const FaceNodes> faces, std::size_t nodeCount,
                                     int level);

} // namespace fem::render::detail
