#pragma once

// REQ-018-01 to 04, NFR-018-01 (design 018 §4.4, §5.6): the measurements of
// DIST, MEASUREGEOM and AREA, without changing the drawing.

#include <fem/geom/drawing.hpp>

#include <tl/expected.hpp>

#include <cstdint>
#include <span>
#include <utility>

namespace fem::geom {

// REQ-018-01: from `a` to `b`; the angles in radians.
struct DistanceReport
{
    double distance = 0.0;
    double dx = 0.0;
    double dy = 0.0;
    double dz = 0.0;
    double angleInXY = 0.0;   // atan2(dy, dx), in [0, 2 pi)
    double angleFromXY = 0.0; // atan2(dz, sqrt(dx^2 + dy^2)), in [-pi / 2, pi / 2]
};

// REQ-018-03, 04
struct AreaReport
{
    double area = 0.0;
    double perimeter = 0.0;     // of the closed figure (with the chord when open)
    bool closedByChord = false; // an open entity, closed by the chord between its ends
};

enum class MeasureError : std::uint8_t {
    NotPlanar, // the points or the entity are not in a plane
    NoArea,    // fewer than three points, or all on a line
    NotACurve, // not an entity this measures (a point, a line, a dimension...)
    Parallel,  // two parallel lines have no angle
};

[[nodiscard]] DistanceReport distanceBetween(const Vec3& a, const Vec3& b);

// The polygon through `polygon` (closed by itself): planar within 1e-9 of
// its diagonal.
[[nodiscard]] tl::expected<AreaReport, MeasureError> areaOf(std::span<const Vec3> polygon);
// A circle, an ellipse (also an arc of one), an arc, a polyline (with arcs)
// or a spline; an open one closed by the chord.
[[nodiscard]] tl::expected<AreaReport, MeasureError> areaOf(const Entity& entity);

// REQ-018-02: the angle between two lines, in [0, pi]: of the sector of the
// four they make that holds `near` (on a line: the sector of the arms that
// point to it). Parallel when parallel; NotACurve when one is not a line.
[[nodiscard]] tl::expected<double, MeasureError> angleBetween(const Entity& a, const Entity& b,
                                                              const Vec3& near);
// The sweep of an arc, in (0, 2 pi]; NotACurve for any other entity.
[[nodiscard]] tl::expected<double, MeasureError> angleOf(const Entity& arc);
// The angle at `vertex` from `a` to `b`, in [0, pi]; NoArea when a point is
// on the vertex.
[[nodiscard]] tl::expected<double, MeasureError> angleAt(const Vec3& vertex, const Vec3& a,
                                                         const Vec3& b);
// The radius of a circle, an arc, or the arc piece of a polyline nearest to
// `near`; NotACurve for any other (a straight piece too).
[[nodiscard]] tl::expected<double, MeasureError> radiusAt(const Entity& entity, const Vec3& near);

// The sector of two lines through `vertex` along `d1` and `d2` (not
// parallel) that holds `near`: the signs (+1 or -1) of the arms. A `near`
// on a line counts on the side of the positive arm.
[[nodiscard]] std::pair<double, double> sectorOf(const Vec3& vertex, const Vec3& d1, const Vec3& d2,
                                                 const Vec3& near);

} // namespace fem::geom
