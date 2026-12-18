#pragma once

// Feature 022 (design §5.2 to §5.8): the 2D mesh of a free region in its
// plane, between the triangulation, the quads and the smoothing.

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <vector>

namespace fem::mesher::detail {

using Vec2 = Eigen::Vector2d;

// Where a point lies on a constraint run (CdtRun): the run and the curve
// parameter; run -1 for an interior point.
struct RunPlace
{
    std::int32_t run = -1;
    double at = 0.0;
};

// A constrained edge: a piece of a run, from `a` to `b` in the order of the
// run.
struct RunEdge
{
    std::int32_t a = 0;
    std::int32_t b = 0;
    std::int32_t run = 0;
    double atA = 0.0;
    double atB = 0.0;
};

struct PlanarMesh
{
    std::vector<Vec2> points;
    std::vector<RunPlace> place;          // per point
    std::vector<std::int32_t> inputPoint; // per point: the input point it is, or -1 (new)
    // Counterclockwise; [3] == -1 for a triangle.
    std::vector<std::array<std::int32_t, 4>> elements;
    std::vector<RunEdge> constrained; // the pieces of all runs, in run order
};

} // namespace fem::mesher::detail
