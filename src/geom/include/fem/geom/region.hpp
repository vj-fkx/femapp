#pragma once

// Feature 019 (design §4.2, §5.4 to §5.8, ADR 0017): the regions. The
// entity (`RegionEntity`) lives in drawing.hpp, with the other shapes.

#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/ucs.hpp>

#include <tl/expected.hpp>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fem::geom {

// REQ-019-13, 14: what REGION found.
struct RegionBuild
{
    std::vector<RegionEntity> regions{}; // NOLINT(readability-redundant-member-init)
    std::vector<EntityId> used{};        // NOLINT(readability-redundant-member-init)
    // Per region, the first entity of its outer loop (its layer and color).
    std::vector<EntityId> firstSources{}; // NOLINT(readability-redundant-member-init)
    std::size_t loops = 0;                // the loops that went into the regions
    // REQ-019-14: the entities left out, by reason.
    std::size_t notPlanar = 0;
    std::size_t selfCrossing = 0;
    std::size_t crossing = 0;
    std::size_t open = 0;
    std::size_t branched = 0;
};

// REQ-019-13, 14 (design §5.4): the regions of the closed loops among the
// lines, polylines, circles, arcs, ellipses and splines of `ids` (the other
// entities are left out without a count). A region parallel to `facing`
// (the normal of the work plane) faces it.
[[nodiscard]] RegionBuild buildRegions(const Drawing& drawing, std::span<const EntityId> ids,
                                       const Vec3& facing = Vec3::UnitZ());

// REQ-019-16 to 18 (design §5.8): UNION and INTERSECT of `first` (or of
// `first` with `second`), SUBTRACT of `second` from `first`, by OpenCASCADE
// inside (ADR 0017). The result faces the normal of the first region; it
// may be empty, or in parts.
enum class RegionBoolean : std::uint8_t { Union, Subtract, Intersect };
enum class BooleanProblem : std::uint8_t { NotCoplanar, Failed };
[[nodiscard]] tl::expected<std::vector<RegionEntity>, BooleanProblem>
regionBoolean(RegionBoolean op, std::span<const RegionEntity> first,
              std::span<const RegionEntity> second, double tol);

// The shape of an edge as an entity shape (a CircleEntity edge stays a
// circle), with the curve in its own sense: `reversed` is left to the caller.
[[nodiscard]] EntityShape edgeShape(const RegionEdge& edge);
// The other way: nullopt for a point, a polyline, a dimension or a region.
[[nodiscard]] std::optional<EdgeShape> asEdgeShape(const EntityShape& shape);
// Every edge of `region` through `map` (an entity in, an entity out, of the
// same kind); throws std::logic_error when `map` gives another kind.
template <typename Map>
void mapEdges(RegionEntity& region, const Map& map)
{
    for (RegionLoop& loop : region.loops) {
        for (RegionEdge& edge : loop) {
            const Entity mapped = map(Entity{.id = {}, .shape = edgeShape(edge)});
            auto shape = asEdgeShape(mapped.shape);
            if (!shape) {
                throw std::logic_error("mapEdges: an edge changed kind");
            }
            edge.shape = std::move(*shape);
        }
    }
}

// REQ-019-21, 22 (design §5.6): triangles that cover the region, each
// counterclockwise about its normal, with chords within `sag` of the curves
// (finite and positive).
[[nodiscard]] std::vector<std::array<Vec3, 3>> regionTriangles(const RegionEntity& region,
                                                               double sag);

// The point where the walk along `edge` starts, and where it ends.
[[nodiscard]] Vec3 edgeStart(const RegionEdge& edge);
[[nodiscard]] Vec3 edgeEnd(const RegionEdge& edge);

// The curves of the edges, in the order of the loops (snaps, picking,
// EXPLODE): one Curve per edge, each in the sense of its curve.
[[nodiscard]] std::vector<std::unique_ptr<Curve>> regionCurves(const RegionEntity& region);

// REQ-019-25: an entity shape per edge.
[[nodiscard]] std::vector<EntityShape> explodedRegion(const RegionEntity& region);

// The points of a loop in the sense it is walked, within the relative sag
// of the 015 of each edge; the last point is not repeated.
[[nodiscard]] std::vector<Vec3> loopPoints(const RegionLoop& loop);

// The loop walked the other way: the edges in reverse order, each reversed.
void reverseLoop(RegionLoop& loop);

// Design §5.4, step 7: the outer loop counterclockwise about `normal` and
// the holes clockwise, by their signed areas.
void orientLoops(RegionEntity& region);

// Design §5.5: the area of `loop` about `normal` by Green's formula,
// positive when it turns counterclockwise.
[[nodiscard]] double signedLoopArea(const RegionLoop& loop, const Vec3& normal);

// REQ-019-19, 20 (design §5.5): in the frame `frame` (origin and axes in
// the plane of the regions).
struct AreaProperties
{
    double area = 0.0;
    double perimeter = 0.0;
    Box box;                                            // in the frame
    Eigen::Vector2d centroid = Eigen::Vector2d::Zero(); // in the frame
    double ixx = 0.0; // about the x axis of the frame: the integral of y^2
    double iyy = 0.0; // about its y axis: the integral of x^2
    double ixy = 0.0; // the integral of x y
    double icx = 0.0; // the same about the centroid, on parallel axes
    double icy = 0.0;
    double icxy = 0.0;
    double radiusX = 0.0; // of gyration, about the centroid: sqrt(icx / area)
    double radiusY = 0.0;
    double i1 = 0.0; // principal, about the centroid, i1 >= i2
    double i2 = 0.0;
    Eigen::Vector2d axis1 = Eigen::Vector2d::UnitX(); // their directions, in the frame
    Eigen::Vector2d axis2 = Eigen::Vector2d::UnitY();
};

// std::nullopt when there are no regions, or they are not in the plane of
// `frame` (within `tol`).
[[nodiscard]] std::optional<AreaProperties> areaProperties(std::span<const RegionEntity> regions,
                                                           const WorkPlane& frame, double tol);

// REQ-019-24: the centroid of the region, in the WCS (its grip).
[[nodiscard]] Vec3 regionCentroid(const RegionEntity& region);

// The frame of MASSPROP: the UCS when `first` lies in its XY (within
// `tol`), else the axes of planeFrame of its normal at the origin of the
// WCS projected on its plane.
[[nodiscard]] WorkPlane massPropFrame(const RegionEntity& first, const Ucs& ucs, double tol);

} // namespace fem::geom
