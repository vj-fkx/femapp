#pragma once

// 016 design §5.7: what the drawing renderer and picker share about the
// curves and the layers.

#include <fem/geom/drawing.hpp>
#include <fem/render/camera.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace fem::render::detail {

// The sag of segmentsOf(entity) without one (015): 1e-3 of the diagonal of
// the box of the curve.
inline constexpr double kRelativeSag = 1e-3;
// The finest level of detail.
inline constexpr int kMaxCurveLevel = 20;

// Whether the entity is drawn from its own vertices: a point, a line, a
// polyline without arc pieces, or a dimension (its derived lines). The
// others are curves, with a level of detail.
[[nodiscard]] bool straightEntity(const geom::Entity& entity);

// REQ-018-13: the filled triangles of an entity: the arrows of a dimension;
// none for the others.
[[nodiscard]] std::vector<std::array<geom::Vec3, 3>> trianglesOf(const geom::Entity& entity);

// REQ-019-21 (design §5.6): the triangles that fill a region, its holes
// left open, with chords within kRelativeSag of the diagonal of its box;
// none for the other entities.
[[nodiscard]] std::vector<std::array<geom::Vec3, 3>> fillOf(const geom::Entity& entity);

// The box of a region, from the boxes of its edges; none for the others.
[[nodiscard]] std::optional<geom::Box> regionBox(const geom::Entity& entity);

// REQ-019b-18, 19: the box of the edges of a region or of a solid; none for
// the others.
[[nodiscard]] std::optional<geom::Box> edgesBox(const geom::Entity& entity);

// REQ-019b-18, 30 (design §5.7): the segments an entity is drawn and picked
// by: a solid by its edges (geom::solidEdges) and its `isolines` per
// direction (geom::solidIsolines), as curves, with chords within `sag` (or
// the default one of each curve); the others by geom::segmentsOf.
[[nodiscard]] std::vector<geom::Segment> drawnSegments(const geom::Entity& entity,
                                                       std::optional<double> sag, int isolines = 0);

// REQ-019b-18 (design §5.7): the shaded faces of the solids, relative to an
// origin, ready for the GPU: a position, a normal and a color per vertex,
// three indices per triangle.
struct FaceVertex
{
    std::array<float, 3> position{};
    std::array<float, 3> normal{};
    std::uint32_t color = 0; // 0xAABBGGRR, the flags in the alpha
};

struct FaceBatch
{
    // NOLINTBEGIN(readability-redundant-member-init): see PolylineEntity::bulges.
    std::vector<FaceVertex> vertices{};
    std::vector<std::uint32_t> indices{};
    // NOLINTEND(readability-redundant-member-init)

    // Adds the triangles of `entity` (geom::solidMesh) in `color`; nothing
    // for the other entities, nor in the Wireframe style.
    void add(const geom::Entity& entity, const geom::Vec3& origin, std::uint32_t color,
             geom::VisualStyle style);
};

// REQ-016-28, REQ-017-33: the points a selected entity is marked at, its
// grips (geom::gripsOf): what is marked is what can be dragged.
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

// REQ-019-09 (design §5.10): the UCS icon, three axes of kUcsIconPx pixels
// along those of the UCS (X red, Y green, Z blue) with their letters, and a
// "W" in the World; at the origin of the UCS when it projects more than
// kUcsIconPx pixels inside the edges of the view, else at the lower right
// corner (the lower left one is the axis gizmo's). Lines in the WCS, drawn
// over everything.
inline constexpr double kUcsIconPx = 60.0;

struct IconLine
{
    geom::Vec3 a = geom::Vec3::Zero();
    geom::Vec3 b = geom::Vec3::Zero();
    geom::Color color;
};

struct UcsIcon
{
    geom::Vec3 anchor = geom::Vec3::Zero(); // where the axes start
    bool atOrigin = false;                  // at the origin of the UCS
    std::vector<IconLine> lines;
    std::size_t letterLines = 0; // the last lines, the strokes of the letters
};

[[nodiscard]] UcsIcon ucsIcon(const Camera& camera, const geom::Ucs& ucs, bool world);

// The screen color of an entity of color `color` (geom::colorOf): the
// white of the layer "0" is `white`; on a locked layer, half way to
// `background`.
[[nodiscard]] geom::Color displayColor(const geom::Color& color, bool locked,
                                       const geom::Color& white, const geom::Color& background);

} // namespace fem::render::detail
