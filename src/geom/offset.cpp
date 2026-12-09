#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/modify.hpp>

#include <tl/expected.hpp>

#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <variant>
#include <vector>

// Feature 017 (design §5.3; REQ-017-10 to 13): the offset.

namespace fem::geom {

namespace {

using OffsetResult = tl::expected<std::vector<EntityShape>, OffsetError>;

// The part of `side - start` across the line, or std::nullopt when the
// line has no length.
std::optional<Vec3> acrossLine(const LineEntity& line, const Vec3& side, double tol)
{
    const Vec3 along = line.end - line.start;
    if (along.norm() <= tol) {
        return std::nullopt;
    }
    const Vec3 u = along.normalized();
    const Vec3 r = side - line.start;
    return Vec3(r - r.dot(u) * u);
}

OffsetResult offsetLine(const LineEntity& line, double distance, const Vec3& side, double tol)
{
    const std::optional<Vec3> across = acrossLine(line, side, tol);
    if (!across) {
        return tl::unexpected(OffsetError::Vanishes);
    }
    if (across->norm() <= tol) {
        return tl::unexpected(OffsetError::OnTheCurve);
    }
    const Vec3 shift = distance * across->normalized();
    return std::vector<EntityShape>{
        LineEntity{.start = line.start + shift, .end = line.end + shift}};
}

// How far `side`, projected on the plane of the circle, lies from its
// center.
double radialDistance(const Vec3& center, const Vec3& normal, const Vec3& side)
{
    const Vec3 n = normal.normalized();
    const Vec3 r = side - center;
    return (r - r.dot(n) * n).norm();
}

// The radius of the concentric circle toward `side`.
tl::expected<double, OffsetError> offsetRadius(const Vec3& center, double radius,
                                               const Vec3& normal, double distance,
                                               const Vec3& side, double tol)
{
    const double rho = radialDistance(center, normal, side);
    if (std::abs(rho - radius) <= tol) {
        return tl::unexpected(OffsetError::OnTheCurve);
    }
    const double out = rho > radius ? radius + distance : radius - distance;
    if (out <= tol) {
        return tl::unexpected(OffsetError::Vanishes);
    }
    return out;
}

} // namespace

tl::expected<std::vector<EntityShape>, OffsetError> offsetOf(const Entity& entity, double distance,
                                                             const Vec3& side, double tol)
{
    if (!std::isfinite(distance) || distance <= tol) {
        return tl::unexpected(OffsetError::ZeroDistance);
    }
    return std::visit(
        [&](const auto& shape) -> OffsetResult {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, LineEntity>) {
                return offsetLine(shape, distance, side, tol);
            } else if constexpr (std::is_same_v<Shape, CircleEntity> ||
                                 std::is_same_v<Shape, ArcEntity>) {
                return offsetRadius(shape.center, shape.radius, shape.normal, distance, side, tol)
                    .map([&](double radius) {
                        Shape out = shape;
                        out.radius = radius;
                        return std::vector<EntityShape>{out};
                    });
            } else if constexpr (std::is_same_v<Shape, PointEntity>) {
                return tl::unexpected(OffsetError::Vanishes);
            } else {
                // Polylines (T11), ellipses and splines (T12).
                throw std::logic_error("offsetOf: not implemented yet for this kind of entity");
            }
        },
        entity.shape);
}

tl::expected<std::vector<EntityShape>, OffsetError> offsetThrough(const Entity& entity,
                                                                  const Vec3& through, double tol)
{
    const auto offsetBy = [&](double distance) -> OffsetResult {
        if (!(distance > tol)) {
            return tl::unexpected(OffsetError::OnTheCurve);
        }
        return offsetOf(entity, distance, through, tol);
    };
    return std::visit(
        [&](const auto& shape) -> OffsetResult {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, LineEntity>) {
                const std::optional<Vec3> across = acrossLine(shape, through, tol);
                if (!across) {
                    return tl::unexpected(OffsetError::Vanishes);
                }
                return offsetBy(across->norm());
            } else if constexpr (std::is_same_v<Shape, CircleEntity> ||
                                 std::is_same_v<Shape, ArcEntity>) {
                return offsetBy(
                    std::abs(radialDistance(shape.center, shape.normal, through) - shape.radius));
            } else if constexpr (std::is_same_v<Shape, PointEntity>) {
                return tl::unexpected(OffsetError::Vanishes);
            } else {
                const std::unique_ptr<Curve> curve = curveOf(entity);
                return offsetBy(closestPoint(*curve, through, tol).distance);
            }
        },
        entity.shape);
}

} // namespace fem::geom
