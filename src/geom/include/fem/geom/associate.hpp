#pragma once

// REQ-018-19 to 24 (design 018 §4.3, §5.3; ADR 0016): the dimensions held
// by the points of the entities, and how they follow an edit.

#include <fem/geom/drawing.hpp>
#include <fem/geom/point_resolver.hpp>

#include <cstddef>
#include <optional>
#include <vector>

namespace fem::geom {

// The points an anchor of kind Grip can hold: the grips of the entity
// (gripsOf), and also the middle of each piece of a polyline (Mid k) and
// the center of each of its arc pieces (Center k), the middle of an arc
// (Mid 0), and the ends of an open ellipse or spline (End 0, 1).
[[nodiscard]] std::vector<Grip> anchorPointsOf(const Entity& entity);

// REQ-018-19: the anchor of a point taken by an object snap: the point of
// the entity there (within the tolerance of the drawing) for an endpoint,
// a midpoint or a center; the two entities of an intersection. None for
// the other snaps (nearest, perpendicular, tangent).
[[nodiscard]] std::optional<Anchor> anchorAt(const Drawing& drawing, const SnapSource& snap,
                                             const Vec3& point);

// The radial anchor of the circle, arc, or arc piece of a polyline under
// `point` (on its curve): its angle in the plane of the curve (and the
// piece). None for any other entity.
[[nodiscard]] std::optional<Anchor> radialAnchor(const Drawing& drawing, EntityId entity,
                                                 const Vec3& point);

// The point an anchor holds now: of an intersection, the one nearest to
// `near`. std::nullopt when it no longer exists.
[[nodiscard]] std::optional<Vec3> evaluate(const Drawing& drawing, const Anchor& anchor,
                                           const Vec3& near);

// REQ-018-20 to 23 (design §5.3): after `edit` was applied to `drawing`,
// the dimensions to change, as an edit to apply after it, and how many lost
// an anchor (REQ-018-22).
struct Followed
{
    DrawingEdit edit;
    std::size_t disassociated = 0;
};
[[nodiscard]] Followed followDimensions(const Drawing& drawing, const DrawingEdit& edit);

} // namespace fem::geom
