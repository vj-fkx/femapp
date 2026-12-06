#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/plane_frame.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

// Feature 016, T14 (design §5.1, §5.4; REQ-016-06, 07, 08): the circle and
// the arc of the commands.

namespace fem::geom {

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;
// A unit normal component below this is zero when the normal is turned up
// (design §5.1): the plane is then vertical.
constexpr double kVertical = 1e-12;

// The point `p` projected onto the plane through `origin` across +Z.
Vec3 onPlaneOf(const Vec3& p, const Vec3& origin)
{
    return {p.x(), p.y(), origin.z()};
}

// The angle of `v` in the axes of `frame`.
double angleOf(const PlaneFrame& frame, const Vec3& v)
{
    return std::atan2(v.dot(frame.y), v.dot(frame.x));
}

// An angle in (-pi, pi].
double wrapped(double angle)
{
    const double out = std::remainder(angle, kTwoPi);
    return out <= -std::numbers::pi ? out + kTwoPi : out;
}

// Whether `angle` is an included angle: neither 0 nor a full turn (NaN is
// not).
bool isTurn(double angle)
{
    return std::abs(angle) > 0.0 && std::abs(angle) < kTwoPi;
}

// The unit normal turned so that n . Z > 0, else n . X > 0, else n . Y > 0.
Vec3 turnedUp(const Vec3& normal)
{
    const Vec3 n = normal.normalized();
    double sign = n.y();
    if (std::abs(n.z()) > kVertical) {
        sign = n.z();
    } else if (std::abs(n.x()) > kVertical) {
        sign = n.x();
    }
    return sign < 0.0 ? Vec3(-n) : n;
}

// The arc of `center` and `radius` about `normal` (unit) from `start` to
// `end` counterclockwise, refused when the radius is zero or its ends meet.
Constructed<ArcEntity> arcOf(const Vec3& center, double radius, const Vec3& normal, double start,
                             double end, double tol)
{
    if (!(radius > tol)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    const double sweep = arcSweep(start, end);
    if (!(2.0 * radius * std::sin(sweep / 2.0) > tol)) {
        return tl::unexpected(ConstructionError::BadAngle);
    }
    return ArcEntity{.center = center,
                     .radius = radius,
                     .normal = normal,
                     .startAngle = wrapped(start),
                     .endAngle = wrapped(end)};
}

struct Circumcircle
{
    Vec3 center;
    double radius = 0.0;
    Vec3 normal;
};

// The circle through three points (design §5.4).
Constructed<Circumcircle> circumcircle(const Vec3& a, const Vec3& b, const Vec3& c, double tol)
{
    const Vec3 u = b - a;
    const Vec3 v = c - a;
    if (!(u.norm() > tol) || !(v.norm() > tol) || !((c - b).norm() > tol)) {
        return tl::unexpected(ConstructionError::Coincident);
    }
    const Vec3 w = u.cross(v);
    const double w2 = w.squaredNorm();
    if (!(w.norm() > tol * std::max(u.norm(), v.norm()))) {
        return tl::unexpected(ConstructionError::Collinear);
    }
    const Vec3 offset = (u.squaredNorm() * v.cross(w) + v.squaredNorm() * w.cross(u)) / (2.0 * w2);
    return Circumcircle{.center = a + offset, .radius = offset.norm(), .normal = turnedUp(w)};
}

// The arc from `s` to `e` (on the plane of `s`) of the signed included
// `angle`, in (-2 pi, 2 pi) and not 0.
Constructed<ArcEntity> arcBySweep(const Vec3& s, const Vec3& e, double angle, double tol)
{
    if (!isTurn(angle)) {
        return tl::unexpected(ConstructionError::BadAngle);
    }
    Vec3 from = s;
    Vec3 to = e;
    if (angle < 0.0) {
        std::swap(from, to);
    }
    const double sweep = std::abs(angle);
    const Vec3 d = to - from;
    const double chord = d.norm();
    // The center is on the bisector, left of from -> to when the sweep is
    // below pi.
    const Vec3 left = Vec3::UnitZ().cross(d) / chord;
    const double half = chord / 2.0;
    const Vec3 center = (from + to) / 2.0 + (half / std::tan(sweep / 2.0)) * left;
    const double radius = half / std::sin(sweep / 2.0);
    const PlaneFrame frame = planeFrame(Vec3::UnitZ());
    return arcOf(center, radius, Vec3::UnitZ(), angleOf(frame, from - center),
                 angleOf(frame, to - center), tol);
}

} // namespace

Constructed<CircleEntity> circleCenterRadius(const Vec3& c, double r, const Vec3& normal,
                                             double tol)
{
    if (!(r > tol) || !std::isfinite(r)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    if (!(normal.norm() > 0.0)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    return CircleEntity{.center = c, .radius = r, .normal = normal.normalized()};
}

Constructed<CircleEntity> circleTwoPoints(const Vec3& a, const Vec3& b, double tol)
{
    const Vec3 bp = onPlaneOf(b, a);
    if (!((bp - a).norm() > tol)) {
        return tl::unexpected(ConstructionError::Coincident);
    }
    return circleCenterRadius((a + bp) / 2.0, (bp - a).norm() / 2.0, Vec3::UnitZ(), tol);
}

Constructed<CircleEntity> circleThreePoints(const Vec3& a, const Vec3& b, const Vec3& c, double tol)
{
    return circumcircle(a, b, c, tol)
        .and_then([tol](const Circumcircle& circle) -> Constructed<CircleEntity> {
            return circleCenterRadius(circle.center, circle.radius, circle.normal, tol);
        });
}

Constructed<ArcEntity> arcThreePoints(const Vec3& start, const Vec3& through, const Vec3& end,
                                      double tol)
{
    return circumcircle(start, through, end, tol)
        .and_then([&](const Circumcircle& circle) -> Constructed<ArcEntity> {
            const PlaneFrame frame = planeFrame(circle.normal);
            const double s = angleOf(frame, start - circle.center);
            const double p = angleOf(frame, through - circle.center);
            const double e = angleOf(frame, end - circle.center);
            // Counterclockwise when `through` comes before `end` from `start`.
            if (arcSweep(s, p) < arcSweep(s, e)) {
                return arcOf(circle.center, circle.radius, circle.normal, s, e, tol);
            }
            return arcOf(circle.center, circle.radius, circle.normal, e, s, tol);
        });
}

Constructed<ArcEntity> arcStartCenterEnd(const Vec3& s, const Vec3& c, const Vec3& e, double tol)
{
    const Vec3 center = onPlaneOf(c, s);
    const Vec3 toEnd = onPlaneOf(e, s) - center;
    const double radius = (s - center).norm();
    if (!(radius > tol)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    if (!(toEnd.norm() > tol)) {
        return tl::unexpected(ConstructionError::Coincident);
    }
    const PlaneFrame frame = planeFrame(Vec3::UnitZ());
    return arcOf(center, radius, Vec3::UnitZ(), angleOf(frame, s - center), angleOf(frame, toEnd),
                 tol);
}

Constructed<ArcEntity> arcStartCenterAngle(const Vec3& s, const Vec3& c, double angle, double tol)
{
    const Vec3 center = onPlaneOf(c, s);
    const double radius = (s - center).norm();
    if (!(radius > tol)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    if (!isTurn(angle)) {
        return tl::unexpected(ConstructionError::BadAngle);
    }
    const double a = angleOf(planeFrame(Vec3::UnitZ()), s - center);
    if (angle > 0.0) {
        return arcOf(center, radius, Vec3::UnitZ(), a, a + angle, tol);
    }
    return arcOf(center, radius, Vec3::UnitZ(), a + angle, a, tol);
}

Constructed<ArcEntity> arcStartCenterChord(const Vec3& s, const Vec3& c, double chord, double tol)
{
    const Vec3 center = onPlaneOf(c, s);
    const double radius = (s - center).norm();
    if (!(radius > tol) || !(std::abs(chord) > tol)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    if (!(std::abs(chord) <= 2.0 * radius + tol)) {
        return tl::unexpected(ConstructionError::BadRatio);
    }
    const double minor = 2.0 * std::asin(std::min(1.0, std::abs(chord) / (2.0 * radius)));
    const double sweep = chord > 0.0 ? minor : kTwoPi - minor;
    const double a = angleOf(planeFrame(Vec3::UnitZ()), s - center);
    return arcOf(center, radius, Vec3::UnitZ(), a, a + sweep, tol);
}

Constructed<ArcEntity> arcStartEndRadius(const Vec3& s, const Vec3& e, double r, double tol)
{
    const Vec3 end = onPlaneOf(e, s);
    const double chord = (end - s).norm();
    if (!(std::abs(r) > tol)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    if (!(chord > tol)) {
        return tl::unexpected(ConstructionError::Coincident);
    }
    if (!(std::abs(r) >= chord / 2.0 - tol)) {
        return tl::unexpected(ConstructionError::BadRatio);
    }
    const double minor = 2.0 * std::asin(std::min(1.0, chord / (2.0 * std::abs(r))));
    return arcBySweep(s, end, r > 0.0 ? minor : kTwoPi - minor, tol);
}

Constructed<ArcEntity> arcStartEndAngle(const Vec3& s, const Vec3& e, double angle, double tol)
{
    const Vec3 end = onPlaneOf(e, s);
    if (!((end - s).norm() > tol)) {
        return tl::unexpected(ConstructionError::Coincident);
    }
    return arcBySweep(s, end, angle, tol);
}

Constructed<ArcEntity> arcStartEndDirection(const Vec3& s, const Vec3& e, const Vec3& tangent,
                                            double tol)
{
    const Vec3 end = onPlaneOf(e, s);
    const Vec3 t{tangent.x(), tangent.y(), 0.0};
    if (!(t.norm() > tol)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    const Vec3 d = end - s;
    if (!(d.norm() > tol)) {
        return tl::unexpected(ConstructionError::Coincident);
    }
    // The center is s + lambda m, m the left normal of the tangent, at the
    // same distance from s and from the end: lambda = |d|^2 / (2 m . d).
    const Vec3 m = Vec3::UnitZ().cross(t).normalized();
    const double across = m.dot(d);
    if (!(std::abs(across) > tol)) {
        return tl::unexpected(ConstructionError::Collinear);
    }
    const double lambda = d.squaredNorm() / (2.0 * across);
    const Vec3 center = s + lambda * m;
    const PlaneFrame frame = planeFrame(Vec3::UnitZ());
    const double a = angleOf(frame, s - center);
    const double b = angleOf(frame, end - center);
    // Left of the tangent: counterclockwise from s.
    return lambda > 0.0 ? arcOf(center, std::abs(lambda), Vec3::UnitZ(), a, b, tol)
                        : arcOf(center, std::abs(lambda), Vec3::UnitZ(), b, a, tol);
}

} // namespace fem::geom
