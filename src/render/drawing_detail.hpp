#pragma once

// 016 design §5.7: what the drawing renderer and picker share about the
// curves and the layers.

#include <fem/geom/drawing.hpp>
#include <fem/render/camera.hpp>

#include <vector>

namespace fem::render::detail {

// The sag of segmentsOf(entity) without one (015): 1e-3 of the diagonal of
// the box of the curve.
inline constexpr double kRelativeSag = 1e-3;
// The finest level of detail.
inline constexpr int kMaxCurveLevel = 20;

// Whether the entity is drawn from its own vertices: a point, a line or a
// polyline without arc pieces. The others are curves, with a level of detail.
[[nodiscard]] bool straightEntity(const geom::Entity& entity);

// REQ-016-28: the points a selected entity is marked at: its vertices (the
// ends of a curve), the center of a circle, an arc or an ellipse, and the
// fit points of a spline (its control points without them). None for a
// point.
[[nodiscard]] std::vector<geom::Vec3> markersOf(const geom::Entity& entity);

// REQ-016-30: the size of a pixel, in world units, at the point of `box`
// closest to the eye; with an orthographic camera, the scale of the view.
// Zero when the eye is in the box (perspective).
[[nodiscard]] double pixelSizeAt(const Camera& camera, const geom::Box& box);

// REQ-016-30: the level L = ceil(log2(relativeSag / (0.5 pixel))) in [0, 20]
// of a curve whose sag without a level is `relativeSag` (finite, > 0), for
// a pixel of `pixel` world units; 20 for a pixel of zero.
[[nodiscard]] int curveLevel(double relativeSag, double pixel);
// The sag of a level: relativeSag 2^-level.
[[nodiscard]] double levelSag(double relativeSag, int level);

// Whether some of `box` may be on the screen: not all its corners beyond
// the same side of the view volume.
[[nodiscard]] bool boxMayBeOnScreen(const Camera& camera, const geom::Box& box);

// The screen color of an entity of color `color` (geom::colorOf): the
// white of the layer "0" is `white`; on a locked layer, half way to
// `background`.
[[nodiscard]] geom::Color displayColor(const geom::Color& color, bool locked,
                                       const geom::Color& white, const geom::Color& background);

} // namespace fem::render::detail
