#pragma once

// Feature 022 (design §5.7, §5.8; REQ-022-08 to 10): the triangles paired
// into quads, every element split into quads, the smoothing and the checks.

#include "detail/planar_mesh.hpp"

#include <cstdint>
#include <functional>
#include <vector>

namespace fem::mesher::detail {

// The middle of a constrained edge: the point and the input point it is
// (-1: a new point). For the border of a Quad region, the fixed odd node
// of the final division (design §5.7.1), else the curve at the middle
// parameter.
using EdgeMiddle = std::function<Vec2(const RunEdge& edge, std::int32_t& inputPoint)>;

// Quality of the quad a, b, c, d (counterclockwise): 1 - max |angle - 90| / 90;
// 0 when not convex.
[[nodiscard]] double quadQuality(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d);

// Greedy pairing of the triangles across unconstrained edges by quality
// (>= minQuality; ties by the least node indices), then each Quad4 split in
// four and each Tri3 in three: all quads. Points keep their places; the
// middles of constrained edges come from `middle` and keep the run (the
// parameter in the middle).
[[nodiscard]] PlanarMesh recombineAndSplit(const PlanarMesh& triangles, const EdgeMiddle& middle,
                                           double minQuality = 0.3);

// Design §5.8: `passes` Laplace passes over the points with fixed[p] false,
// in index order; a move is kept only when the worst element around does
// not get worse and none turns inverted.
void smooth(PlanarMesh& mesh, const std::vector<bool>& fixed, int passes = 5);

// The least interior angle in degrees over the elements, as the MinAngle
// quality metric (REQ-023-06).
[[nodiscard]] double minAngle(const PlanarMesh& mesh);

// REQ-022-10: an element with signed area <= 1e-12 times the mean.
[[nodiscard]] bool hasInverted(const PlanarMesh& mesh);

} // namespace fem::mesher::detail
