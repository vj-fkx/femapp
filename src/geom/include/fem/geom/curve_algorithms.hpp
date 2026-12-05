#pragma once

// Feature 015 (design §4, §5.3): the algorithms on the curves of a drawing.

#include <fem/geom/curve.hpp>

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace fem::geom {

// REQ-015-02: the length of the curve over its domain, and over [a, b]. The
// parameters are clamped to the domain, and [b, a] has the length of [a, b].
// Exact on the lines and the polylines (the distances between the points)
// and on the arcs (r times the angle, design 016 §5.3); within 1e-10
// relative elsewhere (design §5.3).
[[nodiscard]] double length(const Curve& curve);
[[nodiscard]] double length(const Curve& curve, double a, double b);
// REQ-015-02: the t with length(curve, a, t) = s, a clamped to the domain and
// s to [0, length(curve, a, domain.t1)]; the smallest such t where the curve
// stays put.
[[nodiscard]] double parameterAtLength(const Curve& curve, double a, double s);

// REQ-015-05 (REQ-009-06): where a geometric grading makes the divisions
// grow.
enum class Grading : std::uint8_t {
    TowardEnd, // the last division is `ratio` times the first, from start to end
    TowardBoth // symmetric: the largest (middle) division is `ratio` times the end ones
};

// REQ-015-05: the fractions 0 = f0 < f1 < ... < fn = 1 of n divisions
// graded by `ratio` (1 is uniform); the fractions of 009 (design 009 §5.5).
// Throws std::invalid_argument for n < 1 or a ratio that is not finite and
// positive.
[[nodiscard]] std::vector<double> gradedFractions(int n, double ratio, Grading grading);

// REQ-015-05: the parameters at the fractions of the length of [a, b] (a and b
// clamped to the domain and put in order, as in length), one per fraction;
// the fractions are in order in [0, 1], 0 gives a and 1 gives b exactly. On
// a line, an arc, and a stretch of length zero, the fraction is the
// parameter: a + f (b - a).
[[nodiscard]] std::vector<double> divide(const Curve& curve, double a, double b,
                                         std::span<const double> fractions);

// REQ-015-03: the point of a curve closest to p. Among distances within
// `tolerance` of the least, the smallest t wins (design §5.3); on an arc, a
// p on its axis (within `tolerance`) gives the start (design 016 §5.3).
struct CurveProjection
{
    double t = 0.0;
    Vec3 point = Vec3::Zero();
    double distance = 0.0;
};
[[nodiscard]] CurveProjection closestPoint(const Curve& curve, const Vec3& p, double tolerance);

// REQ-015-04: where two curves meet, within `tolerance`.
struct CurveCrossing
{
    double first = 0.0;  // the parameter on the first curve
    double second = 0.0; // the parameter on the second
    Vec3 point = Vec3::Zero();
    // Within `tolerance`, along the curve, of an end of its domain.
    bool firstAtEnd = false;
    bool secondAtEnd = false;
};
// A stretch that the curves share, longer than the tolerance: the
// parameters on each, in order (the second may run the other way).
struct CurveOverlap
{
    Interval first;
    Interval second;
};
struct CurveIntersection
{
    std::vector<CurveCrossing> crossings; // by the parameter on the first curve
    std::vector<CurveOverlap> overlaps;   // likewise
};
// REQ-015-04: the points where a and b meet, one for the points within
// `tolerance` of each other (the smallest parameter on a), and the stretches
// they share; no point on a shared stretch, its ends included. Two lines are
// classified as in 009 (design §5.2); a polyline piece by piece, its
// parameters kept; an arc, or a polyline with arc pieces, with a line, a
// polyline or an arc exactly, piece by piece (design 016 §5.2, §5.3: a
// stretch of one circle across the seam of a closed curve gives two
// overlaps, and a touch near a tangency one point); other curves by their
// approximations and Gauss-Newton (design §5.3).
[[nodiscard]] CurveIntersection intersect(const Curve& a, const Curve& b, double tolerance);
// REQ-015-04: the points where a curve meets itself, the smaller parameter
// first; the ends that neighbour pieces or steps share are no such points.
// The overlaps are those of the pieces of a line or a polyline only.
[[nodiscard]] CurveIntersection selfIntersections(const Curve& curve, double tolerance);
// REQ-015-04, NFR-015-02: where two lines meet, as intersect gives it, without
// allocating: at most one point or one shared stretch. Unlike intersect, it
// does not first test the boxes of the lines (design §14).
struct LineIntersection
{
    std::optional<CurveCrossing> crossing;
    std::optional<CurveOverlap> overlap;
};
[[nodiscard]] LineIntersection intersectLines(const LineCurve& a, const LineCurve& b,
                                              double tolerance);

// REQ-015-06: the parameters, in order from t0 to t1, of points on the curve
// whose chords stay within `sag` of it: a line gives its two ends, a polyline
// its vertices, an arc equal angular steps of at most 2 acos(1 - sag / r)
// and pi / 4 (design 016 §5.3). Elsewhere each interval between breaks starts in 4 steps,
// halved while the curve at 1/4, 1/2 or 3/4 of a step is farther than `sag`
// from its chord or the tangent turns more than 10 degrees in it, up to 2^20
// steps per interval (design §5.3). Throws std::invalid_argument for a sag
// that is not finite and positive.
[[nodiscard]] std::vector<double> tessellate(const Curve& curve, double sag);

// The closest points of the segments a1-b1 and a2-b2: first = a1 + s (b1 -
// a1) and second = a2 + t (b2 - a2), with s and t in [0, 1] (Ericson,
// Real-Time Collision Detection, §5.1.9). Computed relative to a1, so the
// precision does not depend on the distance to the origin (REQ-015-15); used
// by the snaps and the tests.
struct SegmentClosest
{
    double s = 0.0;
    double t = 0.0;
    Vec3 first = Vec3::Zero();
    Vec3 second = Vec3::Zero();
    double distance = 0.0;
};
[[nodiscard]] SegmentClosest closestPoints(const Vec3& a1, const Vec3& b1, const Vec3& a2,
                                           const Vec3& b2);

} // namespace fem::geom
