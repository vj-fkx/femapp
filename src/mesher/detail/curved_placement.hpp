#pragma once

// Feature 029, T06 (design §5.1; ADR 0028): where every higher-order node of
// an elevated mesh goes on the geometry of the drawing, by a fixed priority:
// region border, shell face edge, sweep, shell face interior. Only the
// targets: the smoothing, the checks and the fallback to the chord come
// after (design §5.2, §5.3).

#include "detail/geometry_lookup.hpp"

#include <fem/core/mesh.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <stop_token>
#include <vector>

namespace fem::mesher::detail {

// The higher-order nodes that have a target on the geometry, in increasing
// order, with the target and the drawing item it lies on (a region, a
// surface or a solid). `chord` (empty, or one per node): 1 for a node held at
// the middle of its chord, where it already is exactly (an edge inside a
// layer of a sweep, T17): fixed for the smoothing, not counted as moved onto
// the geometry. On `cancelled`, the lists are empty.
struct PlacementTargets
{
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    std::vector<core::NodeIndex> node{};
    std::vector<geom::Vec3> position{};
    std::vector<geom::EntityId> item{};
    std::vector<std::uint8_t> chord{};
    // NOLINTEND(readability-redundant-member-init)
    bool cancelled = false;
};

// REQ-029-01 to 04, 08, 09, 11 (design §5.1): the targets of the mid-edge
// nodes and, in the Lagrange family, of the face and centre nodes of an
// elevated mesh. A mid-edge node of the edge (a, b), by priority, the first
// that applies:
//  1. a region border (map.borders): halfway along the border curve by arc
//     length (a closed curve: the arc whose midpoint is nearer the chord's);
//  2. the boundary of a face of a surface or skin: the same on the TopoEdge
//     both corners lie on;
//  3. a swept element: in the layer on a wall, halfway along the section
//     curve then swept; in the layer off the walls, held at the chord
//     (`chord`) unless an element of the edge has an edge of the same layer
//     on a curved wall (then none: smoothed); along the sweep,
//     sweepPoint(p, (fa + fb) / 2), also inside the solid; across a wall,
//     the mean arc length and fraction;
//  4. inside a face of a surface or skin: the point of the mean (u, v), by
//     the shortest difference on a periodic surface.
// A Quad9 centre on a shell face: the mean (u, v) of its corners; a face
// node on the wall of a sweep: the mean arc length and fraction of its
// corners; the other centre and face nodes have no target. Nothing for a
// mesh the map does not cover (an imported one). The same result with any
// `threads` (0: all cores); on `stop`, a cancelled result.
[[nodiscard]] PlacementTargets placementTargets(const geom::Drawing& drawing,
                                                const core::Mesh& mesh, const LineMeshMap& map,
                                                const std::stop_token& stop, int threads);
// The same with a lookup already built for the mesh.
[[nodiscard]] PlacementTargets placementTargets(const GeometryLookup& lookup,
                                                const core::Mesh& mesh, const LineMeshMap& map,
                                                const std::stop_token& stop, int threads);

// The parameter halfway by arc length between ta and tb on `curve`. A closed
// curve over [r0, r1] has two arcs between them: the one whose midpoint is
// nearer `chordMiddle`; an open one, [ta, tb] (r0 and r1 unused).
[[nodiscard]] double arcMidParameter(const geom::Curve& curve, double ta, double tb, bool closed,
                                     double r0, double r1, const geom::Vec3& chordMiddle);

// The parameter at the mean arc length of `ts` on `curve` (measured from r0;
// a closed curve over [r0, r1]: each unwrapped to the nearest of the first).
[[nodiscard]] double meanArcParameter(const geom::Curve& curve, std::span<const double> ts,
                                      bool closed, double r0, double r1);

// The mean of `uvs`; in a periodic direction each unwrapped to the nearest
// of the first (the shortest difference modulo the period).
[[nodiscard]] geom::Vec2 meanUv(std::span<const geom::Vec2> uvs,
                                const std::array<std::optional<double>, 2>& period);

} // namespace fem::mesher::detail
