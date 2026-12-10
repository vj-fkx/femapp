#pragma once

#include <fem/geom/command_input.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/mesh_picker.hpp>

#include <optional>
#include <span>
#include <vector>

namespace fem::render {

// REQ-005-25: click, window and crossing selection of drawing entities, on
// the CPU like the mesh picker (ADR 0003).
class DrawingPicker
{
public:
    // The entity under `pixel` closest to the camera: a line or polyline
    // piece, a curve, or a point, within `tolerancePx`. Entities on hidden or
    // locked layers are left out (REQ-016-25).
    [[nodiscard]] std::optional<geom::EntityId> pick(const geom::Drawing& drawing,
                                                     const Camera& camera, const Vec2& pixel,
                                                     double tolerancePx) const;

    // Window (all vertices inside; all of a curve) or crossing (a vertex
    // inside or a piece crossing the rectangle), occluded or not, without
    // the hidden and locked layers. In drawing order.
    [[nodiscard]] std::vector<geom::EntityId>
    pickRect(const geom::Drawing& drawing, const Camera& camera, const PickRect& rect) const;

    // REQ-017-33: the grip (geom::gripsOf) of an editable entity of
    // `selection` under `pixel`, within `tolerancePx`: the nearest to the
    // cursor, then to the camera.
    [[nodiscard]] std::optional<geom::Vec3> gripAt(const geom::Drawing& drawing,
                                                   std::span<const geom::EntityId> selection,
                                                   const Camera& camera, const Vec2& pixel,
                                                   double tolerancePx) const;
};

// REQ-017-14, 15: the ray of a click at `pixel`, for the pick of a part of
// an entity and the fence (in both projections).
[[nodiscard]] geom::Ray rayAt(const Camera& camera, const Vec2& pixel);

} // namespace fem::render
