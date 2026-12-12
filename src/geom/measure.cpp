#include "detail/quadrature.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/measure.hpp>
#include <fem/geom/region.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <optional>
#include <variant>
#include <vector>

namespace fem::geom {

namespace {

constexpr double kRelative = 1e-9;
constexpr double kTwoPi = 2.0 * std::numbers::pi;

// The diagonal of the box of `points`.
double diagonalOf(std::span<const Vec3> points)
{
    if (points.empty()) {
        return 0.0;
    }
    Vec3 lo = points[0];
    Vec3 hi = points[0];
    for (const Vec3& p : points) {
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
    }
    return (hi - lo).norm();
}

// Newell's normal of the polygon, twice its vector area, about its first
// point (so that it holds far from the origin).
Vec3 newell(std::span<const Vec3> points)
{
    Vec3 n = Vec3::Zero();
    const Vec3& o = points[0];
    for (std::size_t i = 0; i < points.size(); ++i) {
        const Vec3 a = points[i] - o;
        const Vec3 b = points[(i + 1) % points.size()] - o;
        n += a.cross(b);
    }
    return n;
}

// Whether every point is within 1e-9 of the diagonal of the plane through
// the first one with the unit normal `n`.
bool planar(std::span<const Vec3> points, const Vec3& n)
{
    const double tol = kRelative * std::max(1.0, diagonalOf(points));
    return std::ranges::all_of(
        points, [&](const Vec3& p) { return std::abs((p - points[0]).dot(n)) <= tol; });
}

// The segment of a circle of sweep `sweep` (signed) and chord `chord`:
// r^2 (theta - sin theta) / 2, with the sign of the sweep.
double circularSegment(double radius, double sweep)
{
    return radius * radius * (sweep - std::sin(sweep)) / 2.0;
}

// Green's formula on a curve, closed by the chord: half the integral of
// ((C - C(t0)) x C') . n over the domain (detail::integrateCurve).
double greenArea(const Curve& curve, const Vec3& n)
{
    const Vec3 origin = curve.point(curve.domain().t0);
    const auto sum = detail::integrateCurve<1>(curve, [&](const CurveDerivatives& d) {
        return Eigen::Matrix<double, 1, 1>((d.point - origin).cross(d.first).dot(n));
    });
    return sum(0) / 2.0;
}

tl::expected<AreaReport, MeasureError> splineArea(const SplineEntity& spline, const Entity& entity)
{
    const std::span<const Vec3> points = spline.controlPoints;
    if (points.size() < 3) {
        return tl::unexpected(MeasureError::NoArea);
    }
    const Vec3 normal = newell(points);
    if (!(normal.norm() > 0.0)) {
        return tl::unexpected(MeasureError::NoArea);
    }
    const Vec3 n = normal.normalized();
    if (!planar(points, n)) {
        return tl::unexpected(MeasureError::NotPlanar);
    }
    const std::unique_ptr<Curve> curve = curveOf(entity);
    AreaReport report;
    report.area = std::abs(greenArea(*curve, n));
    report.perimeter = length(*curve);
    if (!curve->closed()) {
        report.closedByChord = true;
        report.perimeter +=
            (curve->point(curve->domain().t1) - curve->point(curve->domain().t0)).norm();
    }
    if (!(report.area > 0.0)) {
        return tl::unexpected(MeasureError::NoArea);
    }
    return report;
}

tl::expected<AreaReport, MeasureError> polylineArea(const PolylineEntity& polyline,
                                                    const Entity& entity)
{
    const std::vector<Vec3>& v = polyline.vertices;
    if (v.size() < 2) {
        return tl::unexpected(MeasureError::NoArea);
    }
    const Vec3 n = polyline.normal.normalized();
    if (!planar(v, n)) {
        return tl::unexpected(MeasureError::NotPlanar);
    }
    // The polygon of the vertices, signed about the normal, and the
    // segments of the arcs, signed by their bulges.
    double area = v.size() >= 3 ? newell(v).dot(n) / 2.0 : 0.0;
    const std::size_t pieces = polyline.closed ? v.size() : v.size() - 1;
    for (std::size_t k = 0; k < pieces && k < polyline.bulges.size(); ++k) {
        const double bulge = polyline.bulges[k];
        if (bulge == 0.0) {
            continue;
        }
        const double sweep = 4.0 * std::atan(bulge);
        const double chord = (v[(k + 1) % v.size()] - v[k]).norm();
        const double radius = chord / (2.0 * std::abs(std::sin(sweep / 2.0)));
        area += circularSegment(radius, sweep);
    }
    const std::unique_ptr<Curve> curve = curveOf(entity);
    AreaReport report;
    report.area = std::abs(area);
    report.perimeter = curve != nullptr ? length(*curve) : 0.0;
    if (!polyline.closed) {
        report.closedByChord = true;
        report.perimeter += (v.back() - v.front()).norm();
    }
    if (!(report.area > 0.0)) {
        return tl::unexpected(MeasureError::NoArea);
    }
    return report;
}

// The direction of a line entity, or nothing.
std::optional<std::pair<Vec3, Vec3>> lineOf(const Entity& entity)
{
    const auto* line = std::get_if<LineEntity>(&entity.shape);
    if (line == nullptr || line->start == line->end) {
        return std::nullopt;
    }
    return std::pair{line->start, line->end};
}

} // namespace

namespace detail {

// The Gauss-Legendre rule of 16 points on [-1, 1], by Newton on P16.
const GaussRule& gauss16()
{
    static const GaussRule rule = [] {
        constexpr int kPoints = 16;
        GaussRule r;
        for (int i = 0; i < kPoints; ++i) {
            double z = std::cos(std::numbers::pi * (i + 0.75) / (kPoints + 0.5));
            double dp = 0.0;
            for (int iteration = 0; iteration < 100; ++iteration) {
                double p0 = 1.0;
                double p1 = z;
                for (int k = 2; k <= kPoints; ++k) {
                    const double p2 = ((2.0 * k - 1.0) * z * p1 - (k - 1.0) * p0) / k;
                    p0 = p1;
                    p1 = p2;
                }
                dp = kPoints * (z * p1 - p0) / (z * z - 1.0);
                const double step = p1 / dp;
                z -= step;
                if (std::abs(step) < 1e-16) {
                    break;
                }
            }
            r.x[static_cast<std::size_t>(i)] = z;
            r.w[static_cast<std::size_t>(i)] = 2.0 / ((1.0 - z * z) * dp * dp);
        }
        return r;
    }();
    return rule;
}

} // namespace detail

DistanceReport distanceBetween(const Vec3& a, const Vec3& b)
{
    const Vec3 d = b - a;
    DistanceReport report;
    report.distance = d.norm();
    report.dx = d.x();
    report.dy = d.y();
    report.dz = d.z();
    double inXY = std::atan2(d.y(), d.x());
    if (inXY < 0.0) {
        inXY += kTwoPi;
    }
    report.angleInXY = inXY >= kTwoPi ? 0.0 : inXY;
    report.angleFromXY = std::atan2(d.z(), std::hypot(d.x(), d.y()));
    return report;
}

tl::expected<AreaReport, MeasureError> areaOf(std::span<const Vec3> polygon)
{
    if (polygon.size() < 3) {
        return tl::unexpected(MeasureError::NoArea);
    }
    const Vec3 normal = newell(polygon);
    const double diagonal = diagonalOf(polygon);
    // All on a line: twice the area is nothing next to the size squared.
    if (!(normal.norm() > kRelative * diagonal * diagonal)) {
        return tl::unexpected(MeasureError::NoArea);
    }
    if (!planar(polygon, normal.normalized())) {
        return tl::unexpected(MeasureError::NotPlanar);
    }
    AreaReport report;
    report.area = normal.norm() / 2.0;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        report.perimeter += (polygon[(i + 1) % polygon.size()] - polygon[i]).norm();
    }
    return report;
}

tl::expected<AreaReport, MeasureError> areaOf(const Entity& entity)
{
    using Result = tl::expected<AreaReport, MeasureError>;
    return std::visit(
        [&](const auto& shape) -> Result {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, CircleEntity>) {
                return AreaReport{.area = std::numbers::pi * shape.radius * shape.radius,
                                  .perimeter = kTwoPi * shape.radius};
            } else if constexpr (std::is_same_v<Shape, ArcEntity>) {
                const double sweep = arcSweep(shape.startAngle, shape.endAngle);
                const double chord = 2.0 * shape.radius * std::sin(sweep / 2.0);
                return AreaReport{.area = circularSegment(shape.radius, sweep),
                                  .perimeter = shape.radius * sweep + std::abs(chord),
                                  .closedByChord = sweep < kTwoPi};
            } else if constexpr (std::is_same_v<Shape, EllipseEntity>) {
                const double a = shape.majorAxis.norm();
                const double b = a * shape.ratio;
                const std::unique_ptr<Curve> curve = curveOf(entity);
                AreaReport report;
                report.perimeter = length(*curve);
                if (curve->closed()) {
                    report.area = std::numbers::pi * a * b;
                    return report;
                }
                double sweep = std::fmod(shape.endParameter - shape.startParameter, kTwoPi);
                if (sweep <= 0.0) {
                    sweep += kTwoPi;
                }
                // The affine image of a circular segment.
                report.area = a * b * (sweep - std::sin(sweep)) / 2.0;
                report.perimeter +=
                    (curve->point(curve->domain().t1) - curve->point(curve->domain().t0)).norm();
                report.closedByChord = true;
                return report;
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                return polylineArea(shape, entity);
            } else if constexpr (std::is_same_v<Shape, SplineEntity>) {
                return splineArea(shape, entity);
            } else if constexpr (std::is_same_v<Shape, RegionEntity>) {
                // REQ-019-19: the holes turn the other way, and so take
                // their area off; the perimeter is that of all the loops.
                AreaReport report;
                for (const RegionLoop& loop : shape.loops) {
                    report.area += signedLoopArea(loop, shape.normal);
                }
                for (const auto& curve : regionCurves(shape)) {
                    report.perimeter += length(*curve);
                }
                return report;
            } else {
                return tl::unexpected(MeasureError::NotACurve);
            }
        },
        entity.shape);
}

std::pair<double, double> sectorOf(const Vec3& vertex, const Vec3& d1, const Vec3& d2,
                                   const Vec3& near)
{
    // near - vertex = alpha d1 + beta d2, by least squares in the plane.
    const Vec3 w = near - vertex;
    const double a11 = d1.dot(d1);
    const double a12 = d1.dot(d2);
    const double a22 = d2.dot(d2);
    const double b1 = d1.dot(w);
    const double b2 = d2.dot(w);
    const double det = a11 * a22 - a12 * a12;
    const double alpha = (b1 * a22 - b2 * a12) / det;
    const double beta = (a11 * b2 - a12 * b1) / det;
    return {alpha < 0.0 ? -1.0 : 1.0, beta < 0.0 ? -1.0 : 1.0};
}

tl::expected<double, MeasureError> angleBetween(const Entity& a, const Entity& b, const Vec3& near)
{
    const auto la = lineOf(a);
    const auto lb = lineOf(b);
    if (!la || !lb) {
        return tl::unexpected(MeasureError::NotACurve);
    }
    const Vec3 d1 = (la->second - la->first).normalized();
    const Vec3 d2 = (lb->second - lb->first).normalized();
    const Vec3 cross = d1.cross(d2);
    if (!(cross.norm() > kRelative)) {
        return tl::unexpected(MeasureError::Parallel);
    }
    // The vertex: the point of the first line nearest to the second.
    const Vec3 w0 = la->first - lb->first;
    const double c = d1.dot(d2);
    const double t = (c * d2.dot(w0) - d1.dot(w0)) / (1.0 - c * c);
    const Vec3 vertex = la->first + t * d1;
    const auto [s1, s2] = sectorOf(vertex, d1, d2, near);
    return std::acos(std::clamp(s1 * s2 * c, -1.0, 1.0));
}

tl::expected<double, MeasureError> angleOf(const Entity& arc)
{
    if (const auto* shape = std::get_if<ArcEntity>(&arc.shape)) {
        return arcSweep(shape->startAngle, shape->endAngle);
    }
    return tl::unexpected(MeasureError::NotACurve);
}

tl::expected<double, MeasureError> angleAt(const Vec3& vertex, const Vec3& a, const Vec3& b)
{
    const Vec3 u = a - vertex;
    const Vec3 v = b - vertex;
    if (!(u.norm() > 0.0) || !(v.norm() > 0.0)) {
        return tl::unexpected(MeasureError::NoArea);
    }
    // atan2 keeps the precision near 0 and pi.
    return std::atan2(u.cross(v).norm(), u.dot(v));
}

tl::expected<double, MeasureError> radiusAt(const Entity& entity, const Vec3& near)
{
    if (const auto* circle = std::get_if<CircleEntity>(&entity.shape)) {
        return circle->radius;
    }
    if (const auto* arc = std::get_if<ArcEntity>(&entity.shape)) {
        return arc->radius;
    }
    const auto* polyline = std::get_if<PolylineEntity>(&entity.shape);
    if (polyline == nullptr || polyline->vertices.size() < 2) {
        return tl::unexpected(MeasureError::NotACurve);
    }
    // The piece nearest to `near`.
    const std::unique_ptr<Curve> curve = curveOf(entity);
    const auto* pieces = dynamic_cast<const PolylineCurve*>(curve.get());
    if (pieces == nullptr) {
        return tl::unexpected(MeasureError::NotACurve);
    }
    const std::size_t k = pieces->locate(closestPoint(*curve, near, 0.0).t).piece;
    if (pieces->straight(k)) {
        return tl::unexpected(MeasureError::NotACurve);
    }
    return pieces->arcAt(k).radius();
}

} // namespace fem::geom
