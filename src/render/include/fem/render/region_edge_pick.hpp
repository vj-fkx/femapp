#pragma once
// Feature 024 (design §5.4; REQ-024-10): the edge of a region nearest to the
// cursor, to put edge loads, edge springs and edge supports on. Feature 035
// (REQ-035-06): also the edges of the surfaces and of the solids meshed as
// surfaces.

#include <fem/geom/drawing.hpp>
#include <fem/render/camera.hpp>

#include <optional>
#include <span>
#include <variant>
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

// REQ-035-06: an edge of a surface, or of a solid whose mesh type is Surface,
// as geom::shellTopology numbers them.
struct SurfaceEdgePick
{
    geom::EntityId surface{};
    int edge = 0;

    friend bool operator==(const SurfaceEdgePick&, const SurfaceEdgePick&) = default;
};

using EdgePick = std::variant<RegionEdgePick, SurfaceEdgePick>;

// The edge of a region or of a surface of `drawing` drawn nearest to `pixel`,
// within `tolerancePx`; a region's when both lie on the same line, and of two
// edges of surfaces under the same pixel, the one nearer to the viewer. The
// degenerate edges (the poles) are never picked.
[[nodiscard]] std::optional<EdgePick> pickEdge(const geom::Drawing& drawing, const Camera& camera,
                                               const Vec2& pixel, double tolerancePx = 6.0);

// The polyline of an edge of a surface; empty when there is no such edge, or
// it is degenerate.
[[nodiscard]] std::vector<Eigen::Vector3d> surfaceEdgePoints(const geom::Drawing& drawing,
                                                             const SurfaceEdgePick& edge);

} // namespace fem::render
