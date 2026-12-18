#include "drawing_detail.hpp"
#include "pick_util.hpp"

#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/region.hpp>
#include <fem/render/region_edge_pick.hpp>

#include <algorithm>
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

} // namespace

std::optional<RegionEdgePick> pickRegionEdge(const geom::Drawing& drawing, const Camera& camera,
                                             const Vec2& pixel, double tolerancePx,
                                             std::span<const geom::EntityId> regions)
{
    const detail::Projector projector(camera, Eigen::Vector3d::Zero());
    std::optional<RegionEdgePick> best;
    double bestDistance = std::numeric_limits<double>::infinity();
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
                    if (distance <= tolerancePx && distance < bestDistance) {
                        bestDistance = distance;
                        best = RegionEdgePick{.region = entity.id,
                                              .loop = static_cast<int>(l),
                                              .edge = static_cast<int>(e)};
                    }
                }
            }
        }
    }
    return best;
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
