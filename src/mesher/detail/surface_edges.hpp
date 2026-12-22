#pragma once

// Feature 027 (design §5.4; REQ-027-16, 22, 23, 24): the edges of all the
// surfaces and skins to mesh, divided once. Edges that run over the same
// curve (whole or in part, in any direction, in one shell or in two) share
// one division; the nodes that bars and swept solids already have on an edge
// win there. Without OpenCASCADE (ADR 0026).

#include "detail/surface_face.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/face_geometry.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <stop_token>
#include <vector>

namespace fem::mesher::detail {

// A curve sampled at parameters uniform in [first, last], for the boxes and
// the starting points of the projections.
struct CurveSamples
{
    const geom::Curve* curve = nullptr;
    double first = 0.0;
    double last = 1.0;
    std::vector<double> t{};          // NOLINT(readability-redundant-member-init)
    std::vector<geom::Vec3> points{}; // NOLINT(readability-redundant-member-init)
    geom::Box box{};                  // of the samples, grown by a bound of the sag
};

[[nodiscard]] CurveSamples sampleCurve(const geom::Curve& curve, double first, double last,
                                       int count = 32);

// The point of the samples' curve nearest to `p` with t in [lo, hi]
// (Newton from the nearest sampled chord).
[[nodiscard]] geom::CurveProjection nearestOn(const CurveSamples& samples, const geom::Vec3& p,
                                              double lo, double hi);
[[nodiscard]] geom::CurveProjection nearestOn(const CurveSamples& samples, const geom::Vec3& p);

// A shell to mesh.
struct EdgeItem
{
    const geom::ShellTopology* shell = nullptr;
    bool even = false; // REQ-027-18: Quad, the edges get even divisions
};

struct EdgeRegistryInput
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::span<const EdgeItem> items{};
    // The nodes that exist already (bars, swept solids), global 0..n-1; only
    // the ones in `fixedCandidates` may lie on an edge (all when empty).
    std::span<const geom::Vec3> fixedNodes{};
    std::span<const std::int32_t> fixedCandidates{};
    // The element edges and bar pieces between fixed nodes: a stretch of an
    // edge between two consecutive fixed nodes linked by one keeps them.
    std::span<const std::array<std::int32_t, 2>> fixedSegments{};
    // The target size of face `face` of item `item` at a point (> 0); empty:
    // only the curvature of the edges limits it.
    std::function<double(std::size_t item, int face, const geom::Vec3&)> size{};
    double tolerance = 1e-6;
    std::stop_token stop{};
    // NOLINTEND(readability-redundant-member-init)
};

struct EdgeDivision
{
    // The new nodes; node k is the global node fixedNodes.size() + k.
    std::vector<geom::Vec3> nodes{}; // NOLINT(readability-redundant-member-init)
    // Per item, per edge of its shell: the nodes in the edge's own direction
    // (TopoEdge::first to last) with the edge's t, as meshFace wants them.
    // Frozen unless only one face of one item uses the edge and no fixed
    // node lies inside it.
    std::vector<std::vector<FaceEdgeNodes>> edges{}; // NOLINT(readability-redundant-member-init)
    std::size_t pieces = 0;                          // the stretches divided once
    std::size_t shared = 0;                          // of them, the ones used by two or more edges
};

// Design §5.4. Deterministic; nothing when stopped.
[[nodiscard]] std::optional<EdgeDivision> divideEdges(const EdgeRegistryInput& input);

} // namespace fem::mesher::detail
