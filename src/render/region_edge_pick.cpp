#include "drawing_detail.hpp"
#include "pick_util.hpp"

#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/region.hpp>
#include <fem/render/region_edge_pick.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>

namespace fem::render {

namespace {

// The points of a curve, its chords within kRelativeSag of its box.
std::vector<Eigen::Vector3d> curvePoints(const geom::Curve& curve)
{
    const geom::Box box = curve.box();
    const double size = (box.max - box.min).norm();
    const double sag = std::max(size, 1e-12) * detail::kRelativeSag;
    std::vector<Eigen::Vector3d> points;
    for (const double t : geom::tessellate(curve, sag)) {
        points.push_back(curve.point(t));
    }
    return points;
}

// The curve of edge `edge` of loop `loop` of `region`; null when there is none.
std::unique_ptr<geom::Curve> edgeCurve(const geom::RegionEntity& region, int loop, int edge)
{
    if (loop < 0 || edge < 0 || static_cast<std::size_t>(loop) >= region.loops.size() ||
        static_cast<std::size_t>(edge) >= region.loops[static_cast<std::size_t>(loop)].size()) {
        return nullptr;
    }
    auto index = static_cast<std::size_t>(edge);
    for (std::size_t l = 0; l < static_cast<std::size_t>(loop); ++l) {
        index += region.loops[l].size();
    }
    auto curves = geom::regionCurves(region);
    return index < curves.size() ? std::move(curves[index]) : nullptr;
}

// Feature 035: the edges of a surface or of a solid meshed as one; null for
// the other entities.
const geom::ShellTopology* shellOf(const geom::Entity& entity)
{
    if (const auto* surface = std::get_if<geom::SurfaceEntity>(&entity.shape)) {
        return surface->shape ? &geom::shellTopology(*surface) : nullptr;
    }
    const auto* solid = std::get_if<geom::SolidEntity>(&entity.shape);
    return solid != nullptr && solid->shape && solid->mesh.kind == geom::SolidMeshKind::Surface
               ? &geom::shellTopology(*solid)
               : nullptr;
}

template <typename Pick>
struct Nearest
{
    std::optional<Pick> pick;
    double distance = std::numeric_limits<double>::infinity(); // pixels
};

Nearest<RegionEdgePick> nearestRegionEdge(const geom::Drawing& drawing, const Camera& camera,
                                          const Vec2& pixel, double tolerancePx,
                                          std::span<const geom::EntityId> regions)
{
    const detail::Projector projector(camera, Eigen::Vector3d::Zero());
    Nearest<RegionEdgePick> best;
    for (const geom::Entity& entity : drawing.entities()) {
        const auto* region = std::get_if<geom::RegionEntity>(&entity.shape);
        if (region == nullptr || !drawing.visible(entity) ||
            (!regions.empty() && std::ranges::find(regions, entity.id) == regions.end())) {
            continue;
        }
        const auto curves = geom::regionCurves(*region);
        std::size_t index = 0;
        for (std::size_t l = 0; l < region->loops.size(); ++l) {
            for (std::size_t e = 0; e < region->loops[l].size(); ++e, ++index) {
                if (index >= curves.size()) {
                    break;
                }
                const auto points = curvePoints(*curves[index]);
                for (std::size_t k = 0; k + 1 < points.size(); ++k) {
                    const detail::ScreenPoint a = projector.project(points[k]);
                    const detail::ScreenPoint b = projector.project(points[k + 1]);
                    if (!a.inFront || !b.inFront) {
                        continue;
                    }
                    const double distance =
                        detail::distanceToSegment(pixel, a.pixel, b.pixel).first;
                    if (distance <= tolerancePx && distance < best.distance) {
                        best.distance = distance;
                        best.pick = RegionEdgePick{.region = entity.id,
                                                   .loop = static_cast<int>(l),
                                                   .edge = static_cast<int>(e)};
                    }
                }
            }
        }
    }
    return best;
}

Nearest<SurfaceEdgePick> nearestSurfaceEdge(const geom::Drawing& drawing, const Camera& camera,
                                            const Vec2& pixel, double tolerancePx)
{
    // Two edges this close on the screen are told apart by their depth.
    constexpr double kSamePixels = 1.0;
    constexpr double kSameDepth = 1e-3; // of the distance of the camera
    const detail::Projector projector(camera, Eigen::Vector3d::Zero());
    Nearest<SurfaceEdgePick> best;
    double bestDepth = std::numeric_limits<double>::infinity();
    for (const geom::Entity& entity : drawing.entities()) {
        const geom::ShellTopology* shell = drawing.visible(entity) ? shellOf(entity) : nullptr;
        if (shell == nullptr) {
            continue;
        }
        for (std::size_t e = 0; e < shell->edges.size(); ++e) {
            const geom::TopoEdge& edge = shell->edges[e];
            if (edge.degenerate || !edge.curve) {
                continue;
            }
            const auto points = curvePoints(*edge.curve);
            for (std::size_t k = 0; k + 1 < points.size(); ++k) {
                const detail::ScreenPoint a = projector.project(points[k]);
                const detail::ScreenPoint b = projector.project(points[k + 1]);
                if (!a.inFront || !b.inFront) {
                    continue;
                }
                const auto [distance, at] = detail::distanceToSegment(pixel, a.pixel, b.pixel);
                if (distance > tolerancePx) {
                    continue;
                }
                const double depth = a.depth + at * (b.depth - a.depth);
                const bool byDepth = std::abs(distance - best.distance) <= kSamePixels &&
                                     std::abs(depth - bestDepth) > kSameDepth * camera.distance();
                if (byDepth ? depth < bestDepth : distance < best.distance) {
                    best.distance = distance;
                    bestDepth = depth;
                    best.pick = SurfaceEdgePick{.surface = entity.id, .edge = static_cast<int>(e)};
                }
            }
        }
    }
    return best;
}

} // namespace

std::optional<RegionEdgePick> pickRegionEdge(const geom::Drawing& drawing, const Camera& camera,
                                             const Vec2& pixel, double tolerancePx,
                                             std::span<const geom::EntityId> regions)
{
    return nearestRegionEdge(drawing, camera, pixel, tolerancePx, regions).pick;
}

std::optional<EdgePick> pickEdge(const geom::Drawing& drawing, const Camera& camera,
                                 const Vec2& pixel, double tolerancePx)
{
    constexpr double kTie = 1e-3; // pixels: the same line
    const auto region = nearestRegionEdge(drawing, camera, pixel, tolerancePx, {});
    const auto surface = nearestSurfaceEdge(drawing, camera, pixel, tolerancePx);
    if (surface.pick && (!region.pick || surface.distance < region.distance - kTie)) {
        return EdgePick{*surface.pick};
    }
    return region.pick ? std::optional<EdgePick>(*region.pick) : std::nullopt;
}

std::vector<Eigen::Vector3d> surfaceEdgePoints(const geom::Drawing& drawing,
                                               const SurfaceEdgePick& edge)
{
    const geom::Entity* entity = drawing.find(edge.surface);
    const geom::ShellTopology* shell = entity != nullptr ? shellOf(*entity) : nullptr;
    if (shell == nullptr || edge.edge < 0 ||
        static_cast<std::size_t>(edge.edge) >= shell->edges.size()) {
        return {};
    }
    const geom::TopoEdge& found = shell->edges[static_cast<std::size_t>(edge.edge)];
    return found.degenerate || !found.curve ? std::vector<Eigen::Vector3d>{}
                                            : curvePoints(*found.curve);
}

std::vector<Eigen::Vector3d> regionEdgePoints(const geom::Drawing& drawing,
                                              const RegionEdgePick& edge)
{
    const geom::Entity* entity = drawing.find(edge.region);
    const auto* region =
        entity != nullptr ? std::get_if<geom::RegionEntity>(&entity->shape) : nullptr;
    if (region == nullptr) {
        return {};
    }
    const auto curve = edgeCurve(*region, edge.loop, edge.edge);
    return curve ? curvePoints(*curve) : std::vector<Eigen::Vector3d>{};
}

} // namespace fem::render
