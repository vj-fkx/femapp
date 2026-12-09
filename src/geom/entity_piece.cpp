#include <fem/geom/curve.hpp>
#include <fem/geom/modify.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <type_traits>
#include <variant>
#include <vector>

// Feature 017, T05 (design §5.2; REQ-017-17, 29): the piece of an entity
// between two parameters of its curve.

namespace fem::geom {

namespace {

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// An angle in [0, 2 pi).
double normalized(double angle)
{
    const double r = std::fmod(angle, kTwoPi);
    return r < 0.0 ? r + kTwoPi : r;
}

PolylineEntity polylinePiece(const PolylineEntity& polyline, const Curve& curve, double a, double b)
{
    const double n = curve.domain().t1; // the number of pieces
    const auto count = static_cast<std::size_t>(n);
    // Across the seam the pieces go on past n.
    const double end = b <= a ? b + n : b;
    // The point at t in [0, 2n): the vertex itself when t is whole.
    const auto pointAt = [&](double t) -> Vec3 {
        const double whole = std::floor(t);
        const double wrapped = t >= n ? t - n : t;
        if (t == whole) {
            return polyline.vertices[static_cast<std::size_t>(whole) % polyline.vertices.size()];
        }
        return curve.point(wrapped);
    };

    PolylineEntity out{
        .vertices = {pointAt(a)}, .closed = false, .bulges = {}, .normal = polyline.normal};
    double from = a;
    while (from < end) {
        const double piece = std::floor(from);
        const double to = std::min(end, piece + 1.0);
        const auto k = static_cast<std::size_t>(piece) % count;
        out.vertices.push_back(pointAt(to));
        if (!polyline.bulges.empty()) {
            // The local t goes linearly in the angle: the part keeps that
            // fraction of the sweep 4 atan(bulge).
            const double bulge = k < polyline.bulges.size() ? polyline.bulges[k] : 0.0;
            out.bulges.push_back(std::tan((to - from) * std::atan(bulge)));
        }
        from = to;
    }
    return out;
}

// The open clamped spline over [a, t1] and [t0, b] joined at the seam, the
// second part shifted by the period (design §5.2).
SplineEntity splineAcrossSeam(const SplineEntity& spline, const Interval& domain, double a,
                              double b)
{
    const auto p = static_cast<std::size_t>(spline.degree);
    const double period = domain.t1 - domain.t0;
    const SplineEntity first = clampedPart(spline, a, domain.t1);
    SplineEntity second = clampedPart(spline, domain.t0, b);
    for (double& u : second.knots) {
        u += period;
    }
    // The two parts share the homogeneous point at the seam.
    SplineEntity out = first;
    out.knots.pop_back(); // the joint keeps multiplicity p: C0 in representation
    out.knots.insert(out.knots.end(), second.knots.begin() + static_cast<std::ptrdiff_t>(p + 1),
                     second.knots.end());
    out.controlPoints.insert(out.controlPoints.end(), second.controlPoints.begin() + 1,
                             second.controlPoints.end());
    if (!out.weights.empty()) {
        out.weights.insert(out.weights.end(), second.weights.begin() + 1, second.weights.end());
    }
    return out;
}

} // namespace

EntityShape pieceOf(const Entity& entity, double a, double b)
{
    const std::unique_ptr<Curve> curve = curveOf(entity);
    if (curve == nullptr) {
        throw std::invalid_argument("pieceOf: a point has no piece");
    }
    const Interval domain = curve->domain();
    const bool closed = curve->closed();
    const bool inside = domain.t0 <= a && a <= domain.t1 && domain.t0 <= b && b <= domain.t1;
    const bool ordered = a < b || (closed && b < a);
    if (!inside || !ordered) {
        throw std::invalid_argument("pieceOf: a and b must be distinct parameters of the domain, "
                                    "in order unless the entity is closed");
    }
    return std::visit(
        [&](const auto& shape) -> EntityShape {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, LineEntity>) {
                return LineEntity{.start = curve->point(a), .end = curve->point(b)};
            } else if constexpr (std::is_same_v<Shape, PolylineEntity>) {
                return polylinePiece(shape, *curve, a, b);
            } else if constexpr (std::is_same_v<Shape, CircleEntity> ||
                                 std::is_same_v<Shape, ArcEntity>) {
                // The parameter of the arc curve is the angle.
                return ArcEntity{.center = shape.center,
                                 .radius = shape.radius,
                                 .normal = shape.normal,
                                 .startAngle = normalized(a),
                                 .endAngle = normalized(b)};
            } else if constexpr (std::is_same_v<Shape, EllipseEntity>) {
                EllipseEntity out = shape;
                out.startParameter = normalized(a);
                out.endParameter = normalized(b);
                return out;
            } else if constexpr (std::is_same_v<Shape, SplineEntity>) {
                return b < a ? splineAcrossSeam(shape, domain, a, b) : clampedPart(shape, a, b);
            } else {
                throw std::invalid_argument("pieceOf: a point has no piece");
            }
        },
        entity.shape);
}

} // namespace fem::geom
