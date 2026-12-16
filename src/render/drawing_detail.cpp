#include "drawing_detail.hpp"

#include <fem/geom/modify.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <type_traits>
#include <utility>
#include <variant>

namespace fem::render::detail {

bool straightEntity(const geom::Entity& entity)
{
    if (const auto* polyline = std::get_if<geom::PolylineEntity>(&entity.shape)) {
        return std::ranges::all_of(polyline->bulges, [](double b) { return b == 0.0; });
    }
    // REQ-018-13: a dimension by its derived lines (and arrows).
    return std::holds_alternative<geom::PointEntity>(entity.shape) ||
           std::holds_alternative<geom::LineEntity>(entity.shape) ||
           std::holds_alternative<geom::DimensionEntity>(entity.shape);
}

std::vector<std::array<geom::Vec3, 3>> trianglesOf(const geom::Entity& entity)
{
    if (const auto* dimension = std::get_if<geom::DimensionEntity>(&entity.shape)) {
        return dimension->graphics.triangles;
    }
    return {};
}

std::optional<geom::Box> regionBox(const geom::Entity& entity)
{
    const auto* region = std::get_if<geom::RegionEntity>(&entity.shape);
    if (region == nullptr) {
        return std::nullopt;
    }
    std::optional<geom::Box> box;
    for (const auto& curve : geom::regionCurves(*region)) {
        const geom::Box b = curve->box();
        box = box ? geom::Box{.min = box->min.cwiseMin(b.min), .max = box->max.cwiseMax(b.max)} : b;
    }
    return box;
}

std::vector<std::array<geom::Vec3, 3>> fillOf(const geom::Entity& entity)
{
    const auto* region = std::get_if<geom::RegionEntity>(&entity.shape);
    const auto box = regionBox(entity);
    if (region == nullptr || !box) {
        return {};
    }
    const double sag = kRelativeSag * (box->max - box->min).norm();
    if (!(sag > 0.0) || !std::isfinite(sag)) {
        return {};
    }
    return geom::regionTriangles(*region, sag);
}

std::optional<geom::Box> edgesBox(const geom::Entity& entity)
{
    if (const auto* solid = std::get_if<geom::SolidEntity>(&entity.shape)) {
        return geom::solidBox(*solid);
    }
    return regionBox(entity);
}

std::vector<geom::Segment> drawnSegments(const geom::Entity& entity, std::optional<double> sag,
                                         int isolines)
{
    const auto* solid = std::get_if<geom::SolidEntity>(&entity.shape);
    if (solid == nullptr) {
        return sag ? geom::segmentsOf(entity, *sag) : geom::segmentsOf(entity);
    }
    std::vector<geom::Segment> segments;
    const auto add = [&](const geom::EdgeShape& edge) {
        const geom::Entity curve{
            .id = entity.id,
            .shape = std::visit([](const auto& shape) { return geom::EntityShape(shape); }, edge)};
        const auto part = sag ? geom::segmentsOf(curve, *sag) : geom::segmentsOf(curve);
        segments.insert(segments.end(), part.begin(), part.end());
    };
    for (const geom::EdgeShape& edge : geom::solidEdges(*solid)) {
        add(edge);
    }
    for (const geom::EdgeShape& isoline : geom::solidIsolines(*solid, isolines)) {
        add(isoline);
    }
    return segments;
}

void FaceBatch::add(const geom::Entity& entity, const geom::Vec3& origin, std::uint32_t color,
                    geom::VisualStyle style)
{
    const auto* solid = std::get_if<geom::SolidEntity>(&entity.shape);
    if (solid == nullptr || style == geom::VisualStyle::Wireframe) {
        return;
    }
    const geom::SolidMesh& mesh = geom::solidMesh(*solid);
    const auto first = static_cast<std::uint32_t>(vertices.size());
    vertices.reserve(vertices.size() + mesh.positions.size());
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
        const Eigen::Vector3f p = (mesh.positions[i] - origin).cast<float>();
        const Eigen::Vector3f n = i < mesh.normals.size()
                                      ? Eigen::Vector3f(mesh.normals[i].cast<float>())
                                      : Eigen::Vector3f::Zero();
        vertices.push_back(
            {.position = {p.x(), p.y(), p.z()}, .normal = {n.x(), n.y(), n.z()}, .color = color});
    }
    indices.reserve(indices.size() + mesh.indices.size());
    for (const std::uint32_t index : mesh.indices) {
        indices.push_back(first + index);
    }
}

namespace {

// The pixel of a world point, and whether it is in front of the eye.
std::pair<Vec2, bool> pixelOf(const Camera& camera, const geom::Vec3& p)
{
    const Eigen::Vector4d clip = camera.projectionMatrix() * camera.viewMatrix() * p.homogeneous();
    if (!(clip.w() > 0.0)) {
        return {Vec2::Zero(), false};
    }
    return {Vec2((clip.x() / clip.w() + 1.0) * 0.5 * camera.viewportWidth(),
                 (1.0 - clip.y() / clip.w()) * 0.5 * camera.viewportHeight()),
            true};
}

// The strokes of a letter in a unit cell, x to the right and y up.
using Strokes = std::vector<std::array<Vec2, 2>>;

Strokes strokesOf(char letter)
{
    switch (letter) {
    case 'X':
        return {{Vec2(0, 0), Vec2(1, 1)}, {Vec2(0, 1), Vec2(1, 0)}};
    case 'Y':
        return {{Vec2(0, 1), Vec2(0.5, 0.5)},
                {Vec2(1, 1), Vec2(0.5, 0.5)},
                {Vec2(0.5, 0.5), Vec2(0.5, 0)}};
    case 'Z':
        return {{Vec2(0, 1), Vec2(1, 1)}, {Vec2(1, 1), Vec2(0, 0)}, {Vec2(0, 0), Vec2(1, 0)}};
    default: // 'W'
        return {{Vec2(0, 1), Vec2(0.25, 0)},
                {Vec2(0.25, 0), Vec2(0.5, 0.6)},
                {Vec2(0.5, 0.6), Vec2(0.75, 0)},
                {Vec2(0.75, 0), Vec2(1, 1)}};
    }
}

constexpr geom::Color kIconX{.r = 220, .g = 61, .b = 61};
constexpr geom::Color kIconY{.r = 77, .g = 184, .b = 77};
constexpr geom::Color kIconZ{.r = 69, .g = 120, .b = 235};
constexpr geom::Color kIconWorld{.r = 232, .g = 236, .b = 240};
constexpr double kLetterPx = 9.0;
constexpr double kLetterGapPx = 4.0;
// The corner: the anchor this far from the right and bottom edges.
constexpr double kCornerPx = kUcsIconPx + 14.0;

} // namespace

UcsIcon ucsIcon(const Camera& camera, const geom::Ucs& ucs, bool world)
{
    UcsIcon icon;
    const double width = camera.viewportWidth();
    const double height = camera.viewportHeight();
    const auto [originPixel, inFront] = pixelOf(camera, ucs.origin);
    icon.atOrigin = inFront && originPixel.x() > kUcsIconPx &&
                    originPixel.x() < width - kUcsIconPx && originPixel.y() > kUcsIconPx &&
                    originPixel.y() < height - kUcsIconPx;
    icon.anchor = icon.atOrigin
                      ? ucs.origin
                      : camera.focalPlanePoint(Vec2(width - kCornerPx, height - kCornerPx));
    // The size of a pixel there, in world units.
    const double pixel = pixelSizeAt(camera, geom::Box{.min = icon.anchor, .max = icon.anchor});
    const double unit = pixel > 0.0 ? pixel : camera.worldUnitsPerPixel();
    const double length = kUcsIconPx * unit;
    const std::array<std::pair<geom::Vec3, geom::Color>, 3> axes{
        {{ucs.x.normalized(), kIconX}, {ucs.y.normalized(), kIconY}, {ucs.z(), kIconZ}}};
    for (const auto& [axis, color] : axes) {
        icon.lines.push_back({.a = icon.anchor, .b = icon.anchor + length * axis, .color = color});
    }
    // The letters, in the plane of the screen, past the tips.
    const geom::Vec3 right = camera.right();
    const geom::Vec3 up = camera.up();
    const auto put = [&](char letter, const geom::Vec3& at, const geom::Color& color) {
        for (const auto& [p, q] : strokesOf(letter)) {
            const auto world = [&](const Vec2& c) {
                return at + kLetterPx * unit * (c.x() * right + c.y() * up);
            };
            icon.lines.push_back({.a = world(p), .b = world(q), .color = color});
            ++icon.letterLines;
        }
    };
    constexpr std::array<char, 3> kNames{'X', 'Y', 'Z'};
    for (std::size_t k = 0; k < axes.size(); ++k) {
        const geom::Vec3 tip = icon.anchor + (length + kLetterGapPx * unit) * axes.at(k).first;
        // Centred on the point past the tip.
        put(kNames.at(k), tip - 0.5 * kLetterPx * unit * (right + up), axes.at(k).second);
    }
    if (world) {
        put('W',
            icon.anchor + kLetterGapPx * unit * (right - up) -
                (kLetterPx + kLetterGapPx) * unit * up,
            kIconWorld);
    }
    return icon;
}

std::vector<geom::Vec3> markersOf(const geom::Entity& entity)
{
    std::vector<geom::Vec3> markers;
    for (const geom::Grip& grip : geom::gripsOf(entity)) {
        markers.push_back(grip.point);
    }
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
