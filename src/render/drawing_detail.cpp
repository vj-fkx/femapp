#include "drawing_detail.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <type_traits>
#include <variant>

namespace fem::render::detail {

bool straightEntity(const geom::Entity& entity)
{
    if (const auto* polyline = std::get_if<geom::PolylineEntity>(&entity.shape)) {
        return std::ranges::all_of(polyline->bulges, [](double b) { return b == 0.0; });
    }
    return std::holds_alternative<geom::PointEntity>(entity.shape) ||
           std::holds_alternative<geom::LineEntity>(entity.shape);
}

std::vector<geom::Vec3> markersOf(const geom::Entity& entity)
{
    if (std::holds_alternative<geom::PointEntity>(entity.shape)) {
        return {};
    }
    std::vector<geom::Vec3> markers = geom::verticesOf(entity);
    std::visit(
        [&](const auto& shape) {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, geom::CircleEntity> ||
                          std::is_same_v<Shape, geom::ArcEntity> ||
                          std::is_same_v<Shape, geom::EllipseEntity>) {
                markers.push_back(shape.center);
            } else if constexpr (std::is_same_v<Shape, geom::SplineEntity>) {
                const auto& defining =
                    shape.fitPoints.empty() ? shape.controlPoints : shape.fitPoints;
                markers.insert(markers.end(), defining.begin(), defining.end());
            }
        },
        entity.shape);
    return markers;
}

double pixelSizeAt(const Camera& camera, const geom::Box& box)
{
    if (camera.projection() == Projection::Orthographic) {
        return camera.worldUnitsPerPixel();
    }
    const Vec3 eye = camera.position();
    const Vec3 closest = eye.cwiseMax(box.min).cwiseMin(box.max);
    // The depth of that point along the view, for the size of its pixel.
    const double depth = std::max(0.0, (closest - eye).dot(camera.forward()));
    // worldUnitsPerPixel is the size at the target, at camera.distance().
    return camera.worldUnitsPerPixel() * depth / camera.distance();
}

int curveLevel(double relativeSag, double pixel)
{
    if (!(pixel > 0.0)) {
        return kMaxCurveLevel;
    }
    const double level = std::ceil(std::log2(relativeSag / (0.5 * pixel)));
    if (!(level > 0.0)) {
        return 0;
    }
    return level >= kMaxCurveLevel ? kMaxCurveLevel : static_cast<int>(level);
}

double levelSag(double relativeSag, int level)
{
    return std::ldexp(relativeSag, -level);
}

bool boxMayBeOnScreen(const Camera& camera, const geom::Box& box)
{
    // In clip space, relative to the target, so that far coordinates keep
    // their precision.
    const Mat4 clipOf = camera.projectionMatrix() * camera.viewMatrixRelativeToTarget();
    std::array<int, 6> beyond{}; // corners past -x, +x, -y, +y, -z (behind), +z
    for (int corner = 0; corner < 8; ++corner) {
        const Vec3 p((corner & 1) != 0 ? box.max.x() : box.min.x(),
                     (corner & 2) != 0 ? box.max.y() : box.min.y(),
                     (corner & 4) != 0 ? box.max.z() : box.min.z());
        const Eigen::Vector4d c = clipOf * (p - camera.target()).homogeneous();
        beyond[0] += c.x() < -c.w() ? 1 : 0;
        beyond[1] += c.x() > c.w() ? 1 : 0;
        beyond[2] += c.y() < -c.w() ? 1 : 0;
        beyond[3] += c.y() > c.w() ? 1 : 0;
        beyond[4] += c.w() <= 0.0 ? 1 : 0;
        beyond[5] += c.z() > c.w() ? 1 : 0;
    }
    return std::ranges::none_of(beyond, [](int count) { return count == 8; });
}

geom::Color displayColor(const geom::Color& color, bool locked, const geom::Color& white,
                         const geom::Color& background)
{
    const geom::Color own = color == geom::Color{} ? white : color;
    if (!locked) {
        return own;
    }
    const auto half = [](std::uint8_t a, std::uint8_t b) {
        return static_cast<std::uint8_t>((static_cast<int>(a) + static_cast<int>(b) + 1) / 2);
    };
    return {.r = half(own.r, background.r),
            .g = half(own.g, background.g),
            .b = half(own.b, background.b)};
}

} // namespace fem::render::detail
