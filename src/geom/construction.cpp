#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/plane_frame.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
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

// The ellipse of `center` with one half axis `axis` (across +Z) and the
// other `otherHalf` long: the longer one is the major axis.
Constructed<EllipseEntity> ellipseOf(const Vec3& center, const Vec3& axis, double otherHalf,
                                     double tol)
{
    const double half = axis.norm();
    if (!(otherHalf > tol) || !std::isfinite(otherHalf)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    if (otherHalf <= half) {
        return EllipseEntity{.center = center,
                             .majorAxis = axis,
                             .ratio = otherHalf / half,
                             .normal = Vec3::UnitZ(),
                             .startParameter = 0.0,
                             .endParameter = kTwoPi};
    }
    return EllipseEntity{.center = center,
                         .majorAxis = (otherHalf / half) * Vec3::UnitZ().cross(axis),
                         .ratio = half / otherHalf,
                         .normal = Vec3::UnitZ(),
                         .startParameter = 0.0,
                         .endParameter = kTwoPi};
}

// `p` turned by `angle` about `center`, in the plane z = center.z.
Vec3 turned(const Vec3& p, const Vec3& center, double angle)
{
    const Vec3 v = p - center;
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return center + Vec3(c * v.x() - s * v.y(), s * v.x() + c * v.y(), 0.0);
}

// The closed polygon of `sides` vertices about `center`, the first at
// `first`, counterclockwise.
PolylineEntity regularPolygon(int sides, const Vec3& center, const Vec3& first)
{
    PolylineEntity out;
    out.closed = true;
    out.vertices.reserve(static_cast<std::size_t>(sides));
    out.vertices.push_back(first);
    for (int k = 1; k < sides; ++k) {
        out.vertices.push_back(turned(first, center, kTwoPi * k / sides));
    }
    return out;
}

constexpr int kMinSides = 3;
constexpr int kMaxSides = 1024;

// The unit normal and the chord from `from` to `to` in its plane, or why
// there is none.
struct InPlane
{
    Vec3 normal;
    Vec3 to; // to - from, in the plane
};

Constructed<InPlane> inPlane(const Vec3& from, const Vec3& to, const Vec3& normal, double tol)
{
    if (!(normal.norm() > 0.0)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    const Vec3 n = normal.normalized();
    const Vec3 d = to - from;
    if (!(std::abs(d.dot(n)) <= tol)) {
        return tl::unexpected(ConstructionError::OutOfPlane);
    }
    const Vec3 chord = d - d.dot(n) * n;
    if (!(chord.norm() > tol)) {
        return tl::unexpected(ConstructionError::Coincident);
    }
    return InPlane{.normal = n, .to = chord};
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

Constructed<EllipseEntity> ellipseAxisEnds(const Vec3& a, const Vec3& b, double otherHalf,
                                           double tol)
{
    const Vec3 end = onPlaneOf(b, a);
    if (!((end - a).norm() > tol)) {
        return tl::unexpected(ConstructionError::Coincident);
    }
    const Vec3 center = (a + end) / 2.0;
    return ellipseOf(center, end - center, otherHalf, tol);
}

Constructed<EllipseEntity> ellipseCenter(const Vec3& c, const Vec3& axisEnd, double otherHalf,
                                         double tol)
{
    const Vec3 axis = onPlaneOf(axisEnd, c) - c;
    if (!(axis.norm() > tol)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    return ellipseOf(c, axis, otherHalf, tol);
}

Constructed<EllipseEntity> ellipseArc(EllipseEntity full, double startAngle, double endAngle)
{
    // NaN is not in (0, 1].
    if (!(full.ratio > 0.0) || full.ratio > 1.0) {
        return tl::unexpected(ConstructionError::BadRatio);
    }
    if (!std::isfinite(startAngle) || !std::isfinite(endAngle)) {
        return tl::unexpected(ConstructionError::BadAngle);
    }
    const double start = eccentricAnomaly(wrapped(startAngle), full.ratio);
    const double end = eccentricAnomaly(wrapped(endAngle), full.ratio);
    // Equal angles (or a full turn apart) make no arc.
    if (!(arcSweep(start, end) < kTwoPi)) {
        return tl::unexpected(ConstructionError::BadAngle);
    }
    full.startParameter = start;
    full.endParameter = end;
    return full;
}

Constructed<PolylineEntity> rectangle(const Vec3& corner, const Vec3& opposite, double tol)
{
    const Vec3 far = onPlaneOf(opposite, corner);
    const Vec3 d = far - corner;
    if (!(std::abs(d.x()) > tol) || !(std::abs(d.y()) > tol)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    const Vec3 alongX = corner + Vec3(d.x(), 0.0, 0.0);
    const Vec3 alongY = corner + Vec3(0.0, d.y(), 0.0);
    PolylineEntity out;
    out.closed = true;
    // Counterclockwise: along X first when the corners go up and right (or
    // down and left).
    if (d.x() * d.y() > 0.0) {
        out.vertices = {corner, alongX, far, alongY};
    } else {
        out.vertices = {corner, alongY, far, alongX};
    }
    return out;
}

Constructed<PolylineEntity> polygonCenter(int sides, const Vec3& c, const Vec3& radiusPoint,
                                          PolygonFit fit, double tol)
{
    if (sides < kMinSides || sides > kMaxSides) {
        return tl::unexpected(ConstructionError::BadSides);
    }
    const Vec3 p = onPlaneOf(radiusPoint, c);
    if (!((p - c).norm() > tol)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    if (fit == PolygonFit::Inscribed) {
        return regularPolygon(sides, c, p);
    }
    // The first side has its middle at p: its first vertex is p turned back
    // by half a side and pushed out to the circumscribed radius.
    const double half = std::numbers::pi / sides;
    const Vec3 first = c + (turned(p, c, -half) - c) / std::cos(half);
    return regularPolygon(sides, c, first);
}

Constructed<PolylineEntity> polygonEdge(int sides, const Vec3& a, const Vec3& b, double tol)
{
    if (sides < kMinSides || sides > kMaxSides) {
        return tl::unexpected(ConstructionError::BadSides);
    }
    const Vec3 end = onPlaneOf(b, a);
    const Vec3 d = end - a;
    const double side = d.norm();
    if (!(side > tol)) {
        return tl::unexpected(ConstructionError::ZeroLength);
    }
    // The center is on the left of a -> b, the apothem from the middle.
    const double apothem = (side / 2.0) / std::tan(std::numbers::pi / sides);
    const Vec3 center = (a + end) / 2.0 + apothem * Vec3::UnitZ().cross(d) / side;
    PolylineEntity out = regularPolygon(sides, center, a);
    out.vertices[1] = end;
    return out;
}

Constructed<double> tangentBulge(const Vec3& from, const Vec3& tangent, const Vec3& to,
                                 const Vec3& normal, double tol)
{
    return inPlane(from, to, normal, tol)
        .and_then([&](const InPlane& plane) -> Constructed<double> {
            const Vec3 t = tangent - tangent.dot(plane.normal) * plane.normal;
            if (!(t.norm() > 0.0) || !(t.norm() > kVertical * tangent.norm())) {
                return tl::unexpected(ConstructionError::ZeroLength);
            }
            // The sweep of the tangent arc is twice the angle theta from the
            // tangent to the chord: the bulge is tan(theta / 2).
            const Vec3 u = t.normalized();
            const double across = u.cross(plane.to).dot(plane.normal);
            const double along = u.dot(plane.to);
            const double chord = plane.to.norm();
            // Back along the tangent there is no arc (a full turn).
            if (along < 0.0 && !(std::abs(across) > tol)) {
                return tl::unexpected(ConstructionError::Collinear);
            }
            return across / (chord + along);
        });
}

Constructed<double> threePointBulge(const Vec3& from, const Vec3& through, const Vec3& to,
                                    const Vec3& normal, double tol)
{
    return inPlane(from, to, normal, tol)
        .and_then([&](const InPlane& plane) -> Constructed<double> {
            const Vec3 p = through - from;
            if (!(std::abs(p.dot(plane.normal)) <= tol)) {
                return tl::unexpected(ConstructionError::OutOfPlane);
            }
            const Vec3 q = p - p.dot(plane.normal) * plane.normal;
            // u, v: from `through` to the ends.
            const Vec3 u = -q;
            const Vec3 v = plane.to - q;
            if (!(u.norm() > tol) || !(v.norm() > tol)) {
                return tl::unexpected(ConstructionError::Coincident);
            }
            const double cross = plane.to.cross(q).dot(plane.normal);
            if (!(std::abs(cross) > tol * std::max(plane.to.norm(), q.norm()))) {
                return tl::unexpected(ConstructionError::Collinear);
            }
            // The inscribed angle alpha at `through` is half the arc away from
            // it, so the sweep is 2 pi - 2 alpha and |bulge| = cot(alpha / 2)
            // = (|u||v| + u.v) / |u x v|; positive (counterclockwise) when
            // `through` is on the right of the chord.
            const double magnitude = (u.norm() * v.norm() + u.dot(v)) / std::abs(cross);
            return cross < 0.0 ? magnitude : -magnitude;
        });
}

} // namespace fem::geom
