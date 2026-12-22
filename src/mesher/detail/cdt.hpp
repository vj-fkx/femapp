#pragma once

// Feature 022 (design §5.2, §5.6): the constrained Delaunay triangulation
// of a region in its plane and its Ruppert/Chew refinement.

#include "detail/planar_mesh.hpp"

#include <tl/expected.hpp>

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <numbers>
#include <stop_token>
#include <vector>

namespace fem::mesher::detail {

// A chain of constraint segments through input points, in order.
struct CdtRun
{
    std::vector<std::int32_t> points{}; // NOLINT(readability-redundant-member-init)
    // Closed: a last segment from points.back() to points.front(), whose
    // parameter at its end is atEnd.
    bool closed = false;
    // A loop of the border (counts for inside and outside, and its corners
    // for the small angles); else a bar inside (a constraint only).
    bool loop = true;
    // Shared or carrying a bar (ADR 0021): no Steiner point on it.
    bool frozen = false;
    // 027 (design §5.5): a pole of a surface in its parameters, all its
    // points one point of the surface. Never split, and a triangle on it is
    // refined for its size only (with a metric, its shape there is
    // meaningless).
    bool degenerate = false;
    std::vector<double> at{}; // NOLINT(readability-redundant-member-init): per point
    double atEnd = 0.0;
    // The point at a parameter (on the curve); empty: straight segments,
    // split at the middle.
    std::function<Vec2(double)> curve{}; // NOLINT(readability-redundant-member-init)
};

struct CdtInput
{
    // Points of the runs, and free points inside (in no run, REQ-022-13).
    std::vector<Vec2> points{}; // NOLINT(readability-redundant-member-init)
    std::vector<CdtRun> runs{}; // NOLINT(readability-redundant-member-init)
    double tolerance = 1e-9;    // points closer are the same point
};

struct RefineOptions
{
    // The target size at a point (> 0); empty: no size limit.
    std::function<double(const Vec2&)> size{}; // NOLINT(readability-redundant-member-init)
    double maxRatio = std::numbers::sqrt2;     // circumradius / shortest edge: 20.7 degrees
    double sizeFactor = 1.15;                  // too big: R > sizeFactor * h(c) / sqrt(3)
    std::size_t maxPoints = 50'000'000;
    double minSize = 0.0;   // no split below it
    std::stop_token stop{}; // NOLINT(readability-redundant-member-init)
    // 027 (design §5.5 step 3; REQ-027-14, 15): the metric at a point, a
    // symmetric positive definite matrix (the first fundamental form of a
    // surface in its parameters). When set, the refinement measures the
    // circumradius, the shortest edge, the size, the encroachment and the
    // acute corners in the metric (of the centroid of a triangle, of the
    // middle of a segment, of a corner) and inserts the circumcentre in the
    // metric. Where the metric stretches by more than 4 (near a pole) only
    // the size is refined, by the longest edge. The connectivity stays the
    // Euclidean constrained Delaunay one, with the exact predicates, of the
    // input mapped by the constant affine map A (A^T A = the mean metric
    // over the input points), so that a constant metric meshes exactly the
    // affinely mapped domain. `size` and `minSize` are then lengths in the
    // metric, and `tolerance` is scaled by the least stretch of A. Empty:
    // the Euclidean refinement of 022, unchanged.
    std::function<Eigen::Matrix2d(const Vec2&)>
        metric{}; // NOLINT(readability-redundant-member-init)
};

enum class CdtError : std::uint8_t {
    Degenerate,          // fewer than three points not collinear, or a zero-area domain
    CrossingConstraints, // two runs cross away from their points
    TooManyPoints,
    Cancelled,
};

// The triangulation of `input`, inside the loops (odd crossings of loop
// segments), refined by `refine` when given. Points of the result:
// the input points first, in input order (merged ones once), then the new
// ones. Deterministic.
[[nodiscard]] tl::expected<PlanarMesh, CdtError> triangulate(const CdtInput& input,
                                                             const RefineOptions* refine = nullptr);

// Checks for the tests: every triangle constrained-Delaunay (no visible point
// strictly inside its circumcircle), every run present as edges.
[[nodiscard]] bool isConstrainedDelaunay(const PlanarMesh& mesh);

} // namespace fem::mesher::detail
