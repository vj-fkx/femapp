#include "drawing_detail.hpp"
#include "pick_util.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/region.hpp>
#include <fem/render/drawing_picker.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <variant>

namespace fem::render {

namespace {

using detail::Box2;
using detail::Projector;
using detail::ScreenPoint;

// Positions are projected relative to the centre of the drawing, so that
// large coordinates keep their precision (REQ-005-33).
Eigen::Vector3d originOf(const geom::Drawing& drawing)
{
    const auto box = drawing.bounds();
    return box ? Eigen::Vector3d(0.5 * (box->min + box->max)) : Eigen::Vector3d::Zero();
}

// The pixels that the box of a curve covers; none when a corner is behind
// the eye.
std::optional<Box2> screenBoxOf(const Projector& projector, const geom::Box& box,
                                const Eigen::Vector3d& origin)
{
    Box2 screen{.min = Vec2::Constant(std::numeric_limits<double>::infinity()),
                .max = Vec2::Constant(-std::numeric_limits<double>::infinity())};
    for (int corner = 0; corner < 8; ++corner) {
        const geom::Vec3 p((corner & 1) != 0 ? box.max.x() : box.min.x(),
                           (corner & 2) != 0 ? box.max.y() : box.min.y(),
                           (corner & 4) != 0 ? box.max.z() : box.min.z());
        const ScreenPoint s = projector.project(Eigen::Vector3d(p - origin));
        if (!s.inFront) {
            return std::nullopt;
        }
        screen.min = screen.min.cwiseMin(s.pixel);
        screen.max = screen.max.cwiseMax(s.pixel);
    }
    return screen;
}

// 016 §5.7: the pieces of an entity for the picking; a curve with chords
// within `pixels` pixels at its box, or none when its box is not within
// `near` pixels of `around`.
std::vector<geom::Segment> piecesOf(const geom::Entity& entity, const Camera& camera,
                                    const Projector& projector, const Eigen::Vector3d& origin,
                                    double pixels, const std::optional<Box2>& around, double near)
{
    if (detail::straightEntity(entity)) {
        return geom::segmentsOf(entity);
    }
    // REQ-019-22: the edges of a region, by the box of all of them.
    std::optional<geom::Box> boxOf = detail::regionBox(entity);
    if (!boxOf) {
        const auto curve = geom::curveOf(entity);
        if (curve == nullptr) {
            return {};
        }
        boxOf = curve->box();
    }
    const geom::Box box = *boxOf;
    if (around) {
        if (const auto screen = screenBoxOf(projector, box, origin)) {
            const bool apart = screen->max.x() + near < around->min.x() ||
                               screen->min.x() - near > around->max.x() ||
                               screen->max.y() + near < around->min.y() ||
                               screen->min.y() - near > around->max.y();
            if (apart) {
                return {};
            }
        }
    }
    const double sag = pixels * detail::pixelSizeAt(camera, box);
    if (sag > 0.0 && std::isfinite(sag)) {
        return geom::segmentsOf(entity, sag);
    }
    return geom::segmentsOf(entity);
}

// REQ-018-15: a dimension is its lines and the edges of the box of its
// text; none for any other entity.
std::vector<geom::Segment> dimensionPieces(const geom::Entity& entity)
{
    const auto* dimension = std::get_if<geom::DimensionEntity>(&entity.shape);
    if (dimension == nullptr) {
        return {};
    }
    std::vector<geom::Segment> pieces = geom::segmentsOf(entity);
    const auto& box = dimension->graphics.textBox;
    for (std::size_t k = 0; k < box.size(); ++k) {
        pieces.push_back({.a = box[k], .b = box[(k + 1) % box.size()]});
    }
    return pieces;
}

// REQ-019-22 (design §5.6): the point of the interior of a region (out of
// its holes) under `pixel`, by the ray of the pixel on the plane of the
// region and its fill; none for the other entities.
std::optional<geom::Vec3> interiorPoint(const geom::Entity& entity, const Camera& camera,
                                        const Vec2& pixel)
{
    const auto* region = std::get_if<geom::RegionEntity>(&entity.shape);
    if (region == nullptr || region->loops.empty() || region->loops.front().empty()) {
        return std::nullopt;
    }
    const Vec3 n = region->normal.normalized();
    const Vec3 on = geom::edgeStart(region->loops.front().front());
    const Ray ray = camera.rayThrough(pixel);
    const double across = ray.direction.dot(n);
    if (across == 0.0 || !std::isfinite(across)) {
        return std::nullopt; // seen edge on: only its edges are picked
    }
    const double t = (on - ray.origin).dot(n) / across;
    if (!(t > 0.0)) {
        return std::nullopt;
    }
    const Vec3 p = ray.origin + t * ray.direction;
    if (const auto box = detail::regionBox(entity)) {
        const double slack = 1e-9 * std::max(1.0, (box->max - box->min).norm());
        if ((p.array() < box->min.array() - slack).any() ||
            (p.array() > box->max.array() + slack).any()) {
            return std::nullopt;
        }
    }
    // In a triangle of the fill: on the inner side of its three edges.
    for (const auto& tri : detail::fillOf(entity)) {
        bool inside = true;
        for (std::size_t k = 0; k < 3 && inside; ++k) {
            inside = (tri.at((k + 1) % 3) - tri.at(k)).cross(p - tri.at(k)).dot(n) >= 0.0;
        }
        if (inside) {
            return p;
        }
    }
    return std::nullopt;
}

// Whether `pixel` is in the convex quadrilateral `quad` (in either turn).
bool inQuad(const Vec2& pixel, const std::array<Vec2, 4>& quad)
{
    int positive = 0;
    int negative = 0;
    for (std::size_t k = 0; k < quad.size(); ++k) {
        const Vec2 edge = quad[(k + 1) % quad.size()] - quad[k];
        const Vec2 to = pixel - quad[k];
        const double cross = edge.x() * to.y() - edge.y() * to.x();
        positive += cross > 0.0 ? 1 : 0;
        negative += cross < 0.0 ? 1 : 0;
    }
    return positive == 0 || negative == 0;
}

} // namespace

std::optional<geom::EntityId> DrawingPicker::pick(const geom::Drawing& drawing,
                                                  const Camera& camera, const Vec2& pixel,
                                                  double tolerancePx) const
{
    const Eigen::Vector3d origin = originOf(drawing);
    const Projector projector(camera, origin);
    std::optional<geom::EntityId> best;
    double bestDepth = std::numeric_limits<double>::infinity();
    double bestDistance = std::numeric_limits<double>::infinity();
    const auto offer = [&](geom::EntityId id, double distance, double depth) {
        if (distance > tolerancePx) {
            return;
        }
        // Closest to the camera; on equal depth, closest to the cursor.
        constexpr double kSameDepth = 1e-9;
        if (depth < bestDepth - kSameDepth ||
            (depth <= bestDepth + kSameDepth && distance < bestDistance)) {
            best = id;
            bestDepth = depth;
            bestDistance = distance;
        }
    };

    const Box2 click{.min = pixel, .max = pixel};
    for (const geom::Entity& entity : drawing.entities()) {
        // REQ-016-25: not on hidden nor locked layers.
        if (!drawing.editable(entity)) {
            continue;
        }
        if (std::holds_alternative<geom::PointEntity>(entity.shape)) {
            for (const auto& p : geom::verticesOf(entity)) {
                const ScreenPoint s = projector.project(Eigen::Vector3d(p - origin));
                if (s.inFront) {
                    offer(entity.id, (s.pixel - pixel).norm(), s.depth);
                }
            }
            continue;
        }
        // REQ-018-15: a click in the box of the text of a dimension.
        if (const auto* dimension = std::get_if<geom::DimensionEntity>(&entity.shape)) {
            std::array<Vec2, 4> quad{};
            double depth = 0.0;
            bool inFront = true;
            for (std::size_t k = 0; k < quad.size(); ++k) {
                const ScreenPoint s =
                    projector.project(Eigen::Vector3d(dimension->graphics.textBox[k] - origin));
                inFront = inFront && s.inFront;
                quad[k] = s.pixel;
                depth += s.depth / 4.0;
            }
            if (inFront && inQuad(pixel, quad)) {
                offer(entity.id, 0.0, depth);
            }
        }
        // REQ-019-22: a click in the interior of a region, at distance 0.
        if (const auto inside = interiorPoint(entity, camera, pixel)) {
            const ScreenPoint s = projector.project(Eigen::Vector3d(*inside - origin));
            if (s.inFront) {
                offer(entity.id, 0.0, s.depth);
            }
        }
        // 016 §5.7: the chords of a curve within a quarter of the tolerance.
        for (const geom::Segment& segment :
             piecesOf(entity, camera, projector, origin, 0.25 * tolerancePx, click, tolerancePx)) {
            const ScreenPoint a = projector.project(Eigen::Vector3d(segment.a - origin));
            const ScreenPoint b = projector.project(Eigen::Vector3d(segment.b - origin));
            if (!a.inFront || !b.inFront) {
                continue;
            }
            const auto [distance, u] = detail::distanceToSegment(pixel, a.pixel, b.pixel);
            offer(entity.id, distance, a.depth + u * (b.depth - a.depth));
        }
    }
    return best;
}

std::vector<geom::EntityId> DrawingPicker::pickRect(const geom::Drawing& drawing,
                                                    const Camera& camera,
                                                    const PickRect& rect) const
{
    const Eigen::Vector3d origin = originOf(drawing);
    const Projector projector(camera, origin);
    const Box2 box{.min = rect.from.cwiseMin(rect.to), .max = rect.from.cwiseMax(rect.to)};
    const bool crossing = rect.isCrossing();

    std::vector<geom::EntityId> result;
    // Chords within half a pixel of the curves.
    constexpr double kRectSagPx = 0.5;
    for (const geom::Entity& entity : drawing.entities()) {
        // REQ-016-25: not on hidden nor locked layers.
        if (!drawing.editable(entity)) {
            continue;
        }
        bool allInside = true;
        bool anyInside = false;
        bool allInFront = true;
        // A curve is inside when all of its chords are; a dimension when
        // all of its lines and its text are (REQ-018-15).
        const bool dimension = geom::isDimension(entity);
        const bool curve = !detail::straightEntity(entity) || dimension;
        const std::vector<geom::Segment> pieces =
            dimension ? dimensionPieces(entity)
            : curve   ? piecesOf(entity, camera, projector, origin, kRectSagPx, box, 0.0)
                      : std::vector<geom::Segment>{};
        if (curve && pieces.empty()) {
            continue; // its box is apart from the rectangle
        }
        std::vector<geom::Vec3> points =
            curve ? std::vector<geom::Vec3>{} : geom::verticesOf(entity);
        for (const geom::Segment& segment : pieces) {
            points.push_back(segment.a);
            points.push_back(segment.b);
        }
        for (const auto& p : points) {
            const ScreenPoint s = projector.project(Eigen::Vector3d(p - origin));
            const bool inside = s.inFront && box.contains(s.pixel);
            allInside = allInside && inside;
            anyInside = anyInside || inside;
            allInFront = allInFront && s.inFront;
        }
        bool selected = allInside;
        if (!selected && crossing && allInFront) {
            selected = anyInside;
            for (const geom::Segment& segment : curve ? pieces : geom::segmentsOf(entity)) {
                if (selected) {
                    break;
                }
                const ScreenPoint a = projector.project(Eigen::Vector3d(segment.a - origin));
                const ScreenPoint b = projector.project(Eigen::Vector3d(segment.b - origin));
                selected = detail::segmentTouchesBox(a.pixel, b.pixel, box);
            }
            // REQ-019-22: a rectangle inside the interior of a region.
            selected =
                selected || interiorPoint(entity, camera, 0.5 * (box.min + box.max)).has_value();
        }
        if (selected) {
            result.push_back(entity.id);
        }
    }
    return result;
}

std::optional<geom::Vec3> DrawingPicker::gripAt(const geom::Drawing& drawing,
                                                std::span<const geom::EntityId> selection,
                                                const Camera& camera, const Vec2& pixel,
                                                double tolerancePx) const
{
    const Eigen::Vector3d origin = originOf(drawing);
    const Projector projector(camera, origin);
    std::optional<geom::Vec3> best;
    double bestDistance = std::numeric_limits<double>::infinity();
    double bestDepth = std::numeric_limits<double>::infinity();
    for (const geom::EntityId id : selection) {
        const geom::Entity* entity = drawing.find(id);
        // REQ-017-37: no grips on locked (or hidden) layers.
        if (entity == nullptr || !drawing.editable(*entity)) {
            continue;
        }
        for (const geom::Grip& grip : geom::gripsOf(*entity)) {
            const ScreenPoint s = projector.project(Eigen::Vector3d(grip.point - origin));
            if (!s.inFront) {
                continue;
            }
            const double distance = (s.pixel - pixel).norm();
            constexpr double kSame = 1e-9;
            if (distance <= tolerancePx &&
                (distance < bestDistance - kSame ||
                 (distance <= bestDistance + kSame && s.depth < bestDepth))) {
                best = grip.point;
                bestDistance = distance;
                bestDepth = s.depth;
            }
        }
    }
    return best;
}

geom::Ray rayAt(const Camera& camera, const Vec2& pixel)
{
    const Ray ray = camera.rayThrough(pixel);
    return {.origin = ray.origin, .direction = ray.direction};
}

} // namespace fem::render
