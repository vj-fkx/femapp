#pragma once

#include <fem/geom/drawing.hpp>

#include <tl/expected.hpp>

#include <cstdint>
#include <span>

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

// REQ-016-09: the ellipse whose one axis goes from `a` to `b`, the other of
// half length `otherHalf`. The longer of the two is the major axis, so the
// ratio stays in (0, 1] as in DXF; when `otherHalf` is the longer, the major
// axis is across a-b.
[[nodiscard]] Constructed<EllipseEntity> ellipseAxisEnds(const Vec3& a, const Vec3& b,
                                                         double otherHalf, double tol);
// The ellipse of center `c` whose one axis ends at `axisEnd`, the other of
// half length `otherHalf`, with the same swap.
[[nodiscard]] Constructed<EllipseEntity> ellipseCenter(const Vec3& c, const Vec3& axisEnd,
                                                       double otherHalf, double tol);
// The arc of `full` counterclockwise from `startAngle` to `endAngle`
// (radians from its major axis, as AutoCAD), kept as eccentric anomalies;
// refused when they make no arc or a full turn.
[[nodiscard]] Constructed<EllipseEntity> ellipseArc(EllipseEntity full, double startAngle,
                                                    double endAngle);

// REQ-016-03, 10: the spline through the points `fit` (design §5.4), kept
// in `fitPoints`. Open: degree min(3, points - 1) (two points: a line),
// parameters by chord length, the inner knots their averages (Piegl and
// Tiller, 9.2.1). Closed: the periodic cubic through at least 3 points, the
// knots at the chord-length parameters, extended a turn each way. Fewer
// points are TooFewPoints; two consecutive points within tol (also the last
// and the first, closed) are Coincident.
[[nodiscard]] Constructed<SplineEntity> splineThroughPoints(std::span<const Vec3> fit, bool closed,
                                                            double tol);
// The spline of the control points `cv` and the degree (1 to 5, else
// std::invalid_argument): uniform knots, clamped at the ends (open) or
// periodic (closed, the first `degree` points repeated at the end). Fewer
// than degree + 1 points (closed: degree + 1 distinct ones) are
// TooFewPoints; all of them within tol of the first, Coincident.
[[nodiscard]] Constructed<SplineEntity> splineControlPoints(std::span<const Vec3> cv, int degree,
                                                            bool closed, double tol);

// REQ-016-11: the closed polyline of the rectangle of opposite corners
// `corner` and `opposite`, its sides along X and Y, its vertices
// counterclockwise from `corner`.
[[nodiscard]] Constructed<PolylineEntity> rectangle(const Vec3& corner, const Vec3& opposite,
                                                    double tol);

// REQ-016-12: the regular polygon of 3 to 1024 sides, its vertices
// counterclockwise.
enum class PolygonFit : std::uint8_t {
    Inscribed,     // `radiusPoint` is the first vertex
    Circumscribed, // `radiusPoint` is the middle of the first side
};
[[nodiscard]] Constructed<PolylineEntity>
polygonCenter(int sides, const Vec3& c, const Vec3& radiusPoint, PolygonFit fit, double tol);
// The polygon with the side a-b, on the left of a -> b seen from +Z.
[[nodiscard]] Constructed<PolylineEntity> polygonEdge(int sides, const Vec3& a, const Vec3& b,
                                                      double tol);

// REQ-016-13: the bulge of the arc from `from` to `to` tangent to `tangent`
// at `from`, and of the arc through `through`, in the plane of `normal`
// (through `from`). A point off that plane by more than tol is OutOfPlane.
[[nodiscard]] Constructed<double> tangentBulge(const Vec3& from, const Vec3& tangent,
                                               const Vec3& to, const Vec3& normal, double tol);
[[nodiscard]] Constructed<double> threePointBulge(const Vec3& from, const Vec3& through,
                                                  const Vec3& to, const Vec3& normal, double tol);

} // namespace fem::geom
