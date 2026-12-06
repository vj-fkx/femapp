#pragma once

#include <fem/geom/drawing.hpp>

#include <tl/expected.hpp>

#include <cstdint>

// Feature 016 (design §4, §5.4; REQ-016-06 to 13): the pure constructions of
// the drawing commands. `tol` is the drawing's tolerance: lengths at or below
// it are zero. A refused construction gives the reason as std::unexpected.
//
// The plane (design §5.1): unless the points themselves give it (three
// points), the entity is made with the normal +Z in the plane z = the first
// point's z, and the other points are projected onto that plane. An arc runs
// counterclockwise about its normal; one made clockwise is kept with its ends
// swapped.

namespace fem::geom {

enum class ConstructionError : std::uint8_t {
    ZeroLength,   // a radius, axis, side, chord or direction at or below tol
    Collinear,    // three points on a line, or a tangent along the chord
    Coincident,   // two points that must differ are within tol
    BadRatio,     // a ratio out of range: the ellipse's, or a chord longer
                  // than the diameter (a radius below half the chord)
    TooFewPoints, // a spline with fewer points than its degree needs
    OutOfPlane,   // a bulge whose ends are not in the polyline's plane
    BadSides,     // a polygon with other than 3 to 1024 sides
    BadAngle,     // an angle of 0 or of a full turn, or ends that meet
};

template <typename T>
using Constructed = tl::expected<T, ConstructionError>;

// REQ-016-07: the circle of center `c` and radius `r` in the plane of
// `normal` (not zero).
[[nodiscard]] Constructed<CircleEntity> circleCenterRadius(const Vec3& c, double r,
                                                           const Vec3& normal, double tol);
// The circle of diameter a-b (2P).
[[nodiscard]] Constructed<CircleEntity> circleTwoPoints(const Vec3& a, const Vec3& b, double tol);
// The circle through three points (3P), in their plane: the normal is that
// of (b - a) x (c - a), turned so that n . Z > 0 (n . X > 0 for a vertical
// plane, n . Y > 0 for the plane XZ).
[[nodiscard]] Constructed<CircleEntity> circleThreePoints(const Vec3& a, const Vec3& b,
                                                          const Vec3& c, double tol);

// REQ-016-08: the arc from `start` through `through` to `end`, in the plane
// and with the normal of circleThreePoints.
[[nodiscard]] Constructed<ArcEntity> arcThreePoints(const Vec3& start, const Vec3& through,
                                                    const Vec3& end, double tol);
// The arc of center `c` from `s` counterclockwise to the ray from `c`
// through `e`.
[[nodiscard]] Constructed<ArcEntity> arcStartCenterEnd(const Vec3& s, const Vec3& c, const Vec3& e,
                                                       double tol);
// The arc of center `c` from `s` by the included `angle` (radians):
// counterclockwise when positive, clockwise when negative.
[[nodiscard]] Constructed<ArcEntity> arcStartCenterAngle(const Vec3& s, const Vec3& c, double angle,
                                                         double tol);
// The arc of center `c` counterclockwise from `s` with that chord: the minor
// arc when positive, the major one when negative, as AutoCAD.
[[nodiscard]] Constructed<ArcEntity> arcStartCenterChord(const Vec3& s, const Vec3& c, double chord,
                                                         double tol);
// The arc from `s` to `e` of radius |r|, counterclockwise: the minor arc when
// r is positive, the major one when negative, as AutoCAD.
[[nodiscard]] Constructed<ArcEntity> arcStartEndRadius(const Vec3& s, const Vec3& e, double r,
                                                       double tol);
// The arc from `s` to `e` by the included `angle` (radians): counterclockwise
// when positive, clockwise when negative.
[[nodiscard]] Constructed<ArcEntity> arcStartEndAngle(const Vec3& s, const Vec3& e, double angle,
                                                      double tol);
// The arc from `s` to `e` tangent to `tangent` at `s`.
[[nodiscard]] Constructed<ArcEntity> arcStartEndDirection(const Vec3& s, const Vec3& e,
                                                          const Vec3& tangent, double tol);

} // namespace fem::geom
