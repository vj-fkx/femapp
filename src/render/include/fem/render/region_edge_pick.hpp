#pragma once
// Feature 024 (design §5.4; REQ-024-10): the edge of a region nearest to the
// cursor, to put edge loads, edge springs and edge supports on.

#include <fem/geom/drawing.hpp>
#include <fem/render/camera.hpp>

#include <optional>
#include <span>
#include <vector>

namespace fem::render {

struct RegionEdgePick
{
    geom::EntityId region{};
    int loop = 0;
    int edge = 0;

    friend bool operator==(const RegionEdgePick&, const RegionEdgePick&) = default;
};

// The edge (of the regions in `regions`, all of the drawing's when empty)
// whose curve, as drawn by `camera`, passes nearest to `pixel`, within
// `tolerancePx`; nothing otherwise.
[[nodiscard]] std::optional<RegionEdgePick>
pickRegionEdge(const geom::Drawing& drawing, const Camera& camera, const Vec2& pixel,
               double tolerancePx = 6.0, std::span<const geom::EntityId> regions = {});

// The polyline of an edge for its highlight (points along the curve, in
// model coordinates); empty when the edge does not exist.
[[nodiscard]] std::vector<Eigen::Vector3d> regionEdgePoints(const geom::Drawing& drawing,
                                                            const RegionEdgePick& edge);

} // namespace fem::render
