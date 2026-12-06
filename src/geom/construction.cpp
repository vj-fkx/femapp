#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/plane_frame.hpp>

#include <Eigen/Geometry>
#include <Eigen/SparseCore>
#include <Eigen/SparseLU>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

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

constexpr int kMaxSplineDegree = 5;
constexpr int kFitDegree = 3;

// The span k of the knots u with u_k <= t < u_{k+1} inside [u_p, u_{m-p}],
// the last nonempty one at the end.
std::size_t knotSpan(std::span<const double> u, int p, double t)
{
    const auto lo = static_cast<std::size_t>(p);
    const std::size_t hi = u.size() - 1 - lo; // u_{m-p}
    if (t >= u[hi]) {
        std::size_t k = hi - 1;
        while (k > lo && u[k] == u[k + 1]) {
            --k;
        }
        return k;
    }
    const auto after = std::upper_bound(u.begin() + static_cast<std::ptrdiff_t>(lo),
                                        u.begin() + static_cast<std::ptrdiff_t>(hi), t);
    return std::max(lo, static_cast<std::size_t>(after - u.begin()) - 1);
}

// The p + 1 basis functions N_{k-p..k, p}(t) not zero on the span k
// (Piegl and Tiller, A2.2).
std::vector<double> basisFunctions(std::span<const double> u, std::size_t k, int p, double t)
{
    const auto q = static_cast<std::size_t>(p);
    std::vector<double> n(q + 1, 0.0);
    std::vector<double> left(q + 1, 0.0);
    std::vector<double> right(q + 1, 0.0);
    n[0] = 1.0;
    for (std::size_t j = 1; j <= q; ++j) {
        left[j] = t - u[k + 1 - j];
        right[j] = u[k + j] - t;
        double saved = 0.0;
        for (std::size_t r = 0; r < j; ++r) {
            const double temp = n[r] / (right[r + 1] + left[j - r]);
            n[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n[j] = saved;
    }
    return n;
}

// The control points P_0..P_{count-1} with sum_i N_{i,p}(params_k) P_{i mod
// count} = points_k - origin, for the knots u: the interpolation system,
// banded (open) or cyclic (closed). Empty when it is singular.
using SparseMatrix = Eigen::SparseMatrix<double, Eigen::ColMajor, Eigen::Index>;

std::vector<Vec3> interpolate(std::span<const Vec3> points, const Vec3& origin,
                              std::span<const double> params, std::span<const double> u, int p)
{
    const auto count = static_cast<Eigen::Index>(points.size());
    std::vector<Eigen::Triplet<double, Eigen::Index>> entries;
    entries.reserve(points.size() * static_cast<std::size_t>(p + 1));
    Eigen::MatrixX3d rhs(count, 3);
    for (Eigen::Index row = 0; row < count; ++row) {
        const double t = params[static_cast<std::size_t>(row)];
        const std::size_t k = knotSpan(u, p, t);
        const std::vector<double> n = basisFunctions(u, k, p, t);
        for (std::size_t j = 0; j < n.size(); ++j) {
            if (n[j] != 0.0) {
                const auto column = static_cast<Eigen::Index>(k - static_cast<std::size_t>(p) + j);
                entries.emplace_back(row, column % count, n[j]);
            }
        }
        rhs.row(row) = (points[static_cast<std::size_t>(row)] - origin).transpose();
    }
    SparseMatrix matrix(count, count);
    matrix.setFromTriplets(entries.begin(), entries.end()); // sums repeated entries
    Eigen::SparseLU<SparseMatrix> solver;
    solver.compute(matrix);
    if (solver.info() != Eigen::Success) {
        return {};
    }
    const Eigen::MatrixX3d solved = solver.solve(rhs);
    std::vector<Vec3> out;
    out.reserve(points.size());
    for (Eigen::Index i = 0; i < count; ++i) {
        out.emplace_back(origin + solved.row(i).transpose());
    }
    return out;
}

// The points projected onto the plane z of the first.
std::vector<Vec3> onPlaneOfFirst(std::span<const Vec3> points)
{
    std::vector<Vec3> out;
    out.reserve(points.size());
    for (const Vec3& p : points) {
        out.push_back(onPlaneOf(p, points.front()));
    }
    return out;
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

Constructed<SplineEntity> splineThroughPoints(std::span<const Vec3> fit, bool closed, double tol)
{
    const std::size_t least = closed ? 3 : 2;
    if (fit.size() < least) {
        return tl::unexpected(ConstructionError::TooFewPoints);
    }
    const std::vector<Vec3> q = onPlaneOfFirst(fit);
    const std::size_t n = q.size();
    // The chords, with the one back to the start when closed.
    const std::size_t chords = closed ? n : n - 1;
    std::vector<double> params(chords + 1, 0.0);
    for (std::size_t k = 0; k < chords; ++k) {
        const double chord = (q[(k + 1) % n] - q[k]).norm();
        if (!(chord > tol)) {
            return tl::unexpected(ConstructionError::Coincident);
        }
        params[k + 1] = params[k] + chord;
    }
    const double total = params.back();
    for (double& t : params) {
        t /= total;
    }
    params.back() = 1.0;

    SplineEntity out;
    out.fitPoints = q;
    out.closed = closed;
    if (!closed) {
        // Piegl and Tiller A9.1: the knots average p parameters.
        const int p = std::min(kFitDegree, static_cast<int>(n) - 1);
        const auto q1 = static_cast<std::size_t>(p);
        std::vector<double> u(n + q1 + 1, 0.0);
        for (std::size_t j = 1; j + q1 < n; ++j) {
            double sum = 0.0;
            for (std::size_t i = j; i < j + q1; ++i) {
                sum += params[i];
            }
            u[j + q1] = sum / static_cast<double>(p);
        }
        std::fill(u.end() - static_cast<std::ptrdiff_t>(q1 + 1), u.end(), 1.0);
        std::vector<Vec3> points = interpolate(q, q.front(), params, u, p);
        if (points.empty()) {
            return tl::unexpected(ConstructionError::Coincident);
        }
        // The ends are the first and last points, exactly.
        points.front() = q.front();
        points.back() = q.back();
        out.degree = p;
        out.controlPoints = std::move(points);
        out.knots = std::move(u);
        return out;
    }
    // Periodic cubic: the knots u_{3+k} = t_k (k = 0..n), a turn before and
    // after; n points and the first three again.
    const int p = kFitDegree;
    const auto q3 = static_cast<std::size_t>(p);
    std::vector<double> u(n + 2 * q3 + 1, 0.0);
    for (std::size_t k = 0; k <= n; ++k) {
        u[q3 + k] = params[k];
    }
    for (std::size_t i = 1; i <= q3; ++i) {
        u[q3 - i] = params[n - i] - 1.0;
        u[q3 + n + i] = params[i] + 1.0;
    }
    std::vector<Vec3> points =
        interpolate(q, q.front(), std::span<const double>(params).first(n), u, p);
    if (points.empty()) {
        return tl::unexpected(ConstructionError::Coincident);
    }
    for (std::size_t i = 0; i < q3; ++i) {
        points.push_back(points[i]);
    }
    out.degree = p;
    out.controlPoints = std::move(points);
    out.knots = std::move(u);
    return out;
}

Constructed<SplineEntity> splineControlPoints(std::span<const Vec3> cv, int degree, bool closed,
                                              double tol)
{
    if (degree < 1 || degree > kMaxSplineDegree) {
        throw std::invalid_argument("splineControlPoints: the degree must be 1 to 5");
    }
    const auto p = static_cast<std::size_t>(degree);
    if (cv.size() < p + 1) {
        return tl::unexpected(ConstructionError::TooFewPoints);
    }
    const std::vector<Vec3> points = onPlaneOfFirst(cv);
    if (closed) {
        // At least degree + 1 points apart from one another.
        std::vector<Vec3> distinct;
        for (const Vec3& x : points) {
            const bool seen = std::ranges::any_of(
                distinct, [&](const Vec3& y) { return !((x - y).norm() > tol); });
            if (!seen) {
                distinct.push_back(x);
            }
        }
        if (distinct.size() < p + 1) {
            return tl::unexpected(ConstructionError::TooFewPoints);
        }
    } else if (std::ranges::all_of(
                   points, [&](const Vec3& x) { return !((x - points.front()).norm() > tol); })) {
        return tl::unexpected(ConstructionError::Coincident);
    }
    SplineEntity out;
    out.degree = degree;
    out.closed = closed;
    out.controlPoints = points;
    const std::size_t n = points.size();
    if (closed) {
        // Periodic: the first p points again, the knots 0, 1, 2, ...
        for (std::size_t i = 0; i < p; ++i) {
            out.controlPoints.push_back(points[i]);
        }
        out.knots.resize(n + 2 * p + 1);
        for (std::size_t i = 0; i < out.knots.size(); ++i) {
            out.knots[i] = static_cast<double>(i);
        }
        return out;
    }
    // Clamped: p + 1 zeros, 1, 2, ..., n - p, p + 1 times.
    out.knots.resize(n + p + 1);
    for (std::size_t i = 0; i < out.knots.size(); ++i) {
        out.knots[i] = static_cast<double>(std::clamp(i, p, n) - p);
    }
    return out;
}

} // namespace fem::geom
