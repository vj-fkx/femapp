// 016 T31: REQ-016-25, 30 — the level of detail of the curves, their colors
// and the picking on layers (design 016 §5.7).

#include "drawing_detail.hpp"
#include "selection_overlay.hpp"

#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/drawing_picker.hpp>

#include <QPainterPath>
#include <QPointF>
#include <QRectF>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <vector>

using fem::geom::Color;
using fem::geom::Drawing;
using fem::geom::EntityId;
using fem::geom::Vec3;
using fem::render::Camera;
using fem::render::DrawingPicker;
using fem::render::PickRect;
using fem::render::Vec2;
namespace detail = fem::render::detail;

namespace {

constexpr int kWidth = 800;
constexpr int kHeight = 600;
constexpr double kTolerance = 5.0;

Camera topCamera(const Drawing& drawing)
{
    Camera camera;
    camera.setViewportSize(kWidth, kHeight);
    camera.setProjection(fem::render::Projection::Orthographic);
    camera.setStandardView(fem::render::StandardView::Top);
    const auto box = drawing.bounds().value_or(fem::geom::Box{});
    camera.fit({.min = box.min, .max = box.max});
    return camera;
}

Vec2 toPixel(const Camera& camera, const Vec3& world)
{
    const Eigen::Vector4d clip =
        camera.projectionMatrix() * camera.viewMatrix() * world.homogeneous();
    return {(clip.x() / clip.w() + 1.0) * 0.5 * kWidth,
            (1.0 - clip.y() / clip.w()) * 0.5 * kHeight};
}

EntityId add(Drawing& drawing, fem::geom::EntityShape shape)
{
    const EntityId id = drawing.nextId();
    drawing.apply({.removed = {}, .added = {{.id = id, .shape = std::move(shape)}}});
    return id;
}

std::vector<EntityId> sorted(std::vector<EntityId> ids)
{
    std::ranges::sort(ids);
    return ids;
}

} // namespace

// REQ-016-30: L = ceil(log2(sag / (0.5 pixel))) in [0, 20], and the sag of
// a level within half a pixel.
TEST_CASE("the level of detail of a curve", "[render][drawing][curve]")
{
    const double sag = 0.01;
    CHECK(detail::curveLevel(sag, 0.02) == 0);
    CHECK(detail::curveLevel(sag, 1.0) == 0);
    CHECK(detail::curveLevel(sag, 0.005) == 2);
    CHECK(detail::curveLevel(sag, 0.004) == 3);
    CHECK(detail::curveLevel(sag, 1e-12) == detail::kMaxCurveLevel);
    CHECK(detail::curveLevel(sag, 0.0) == detail::kMaxCurveLevel);
    CHECK(detail::levelSag(sag, 3) == 0.00125);
    for (int step = 0; step < 32; ++step) {
        const double pixel = 1e-6 * std::pow(1.37, step); // up to 0.017
        CAPTURE(pixel);
        const int level = detail::curveLevel(sag, pixel);
        const double chord = detail::levelSag(sag, level);
        CHECK(chord <= 0.5 * pixel * (1.0 + 1e-12));
        CHECK(chord > 0.25 * pixel);
        // Zooming by less than a factor of two moves at most one level.
        CHECK(detail::curveLevel(sag, pixel * 1.9) >= level - 1);
    }
}

// REQ-016-30: the pixel at the curve, and whether it may be on the screen.
TEST_CASE("the pixel at a curve and the curves off the screen", "[render][drawing][curve]")
{
    Camera camera;
    camera.setViewportSize(kWidth, kHeight);
    camera.setStandardView(fem::render::StandardView::Top);
    camera.fit({.min = Vec3(-10, -10, 0), .max = Vec3(10, 10, 0)});
    const Vec3 target = camera.target();
    const fem::geom::Box atTarget{.min = target, .max = target};

    SECTION("perspective: the depth of the closest point")
    {
        camera.setProjection(fem::render::Projection::Perspective);
        CHECK(std::abs(detail::pixelSizeAt(camera, atTarget) - camera.worldUnitsPerPixel()) <=
              1e-12 * camera.worldUnitsPerPixel());
        // Half as far: half the pixel.
        const Vec3 half = 0.5 * (target + camera.position());
        CHECK(std::abs(detail::pixelSizeAt(camera, {.min = half, .max = half}) -
                       0.5 * camera.worldUnitsPerPixel()) <= 1e-9 * camera.worldUnitsPerPixel());
        const Vec3 eye = camera.position();
        CHECK(detail::pixelSizeAt(camera, {.min = eye - Vec3::Ones(), .max = eye + Vec3::Ones()}) ==
              0.0);
    }
    SECTION("orthographic: the scale of the view")
    {
        camera.setProjection(fem::render::Projection::Orthographic);
        const fem::geom::Box far{.min = target + Vec3(0, 0, -1e3),
                                 .max = target + Vec3(1, 1, -1e3)};
        CHECK(detail::pixelSizeAt(camera, far) == camera.worldUnitsPerPixel());
    }
    for (const auto projection :
         {fem::render::Projection::Perspective, fem::render::Projection::Orthographic}) {
        camera.setProjection(projection);
        CHECK(detail::boxMayBeOnScreen(camera, atTarget));
        CHECK(detail::boxMayBeOnScreen(camera, {.min = Vec3(-50, -1, 0), .max = Vec3(50, 1, 0)}));
        CHECK_FALSE(
            detail::boxMayBeOnScreen(camera, {.min = Vec3(100, 0, 0), .max = Vec3(110, 5, 0)}));
    }
}

// 016 §5.7: the colors on the screen.
TEST_CASE("the screen colors of entities", "[render][drawing][layer]")
{
    const Color white{.r = 232, .g = 236, .b = 240};
    const Color background{.r = 38, .g = 41, .b = 48};
    CHECK(detail::displayColor(Color{}, false, white, background) == white);
    const Color red{.r = 255, .g = 0, .b = 0};
    CHECK(detail::displayColor(red, false, white, background) == red);
    CHECK(detail::displayColor(red, true, white, background) == Color{.r = 147, .g = 21, .b = 24});
    CHECK(detail::displayColor(Color{}, true, white, background) ==
          Color{.r = 135, .g = 139, .b = 144});

    CHECK(detail::straightEntity({.id = EntityId{1}, .shape = fem::geom::PointEntity{}}));
    CHECK(detail::straightEntity({.id = EntityId{1}, .shape = fem::geom::LineEntity{}}));
    CHECK(detail::straightEntity(
        {.id = EntityId{1},
         .shape = fem::geom::PolylineEntity{
             .vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0)}, .closed = false, .bulges = {0.0}}}));
    CHECK_FALSE(detail::straightEntity(
        {.id = EntityId{1},
         .shape = fem::geom::PolylineEntity{
             .vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0)}, .closed = false, .bulges = {0.5}}}));
    CHECK_FALSE(detail::straightEntity({.id = EntityId{1}, .shape = fem::geom::CircleEntity{}}));
}

// REQ-016-25, 30: the picker leaves out the hidden and locked layers, and
// picks curves along them.
TEST_CASE("picking curves and layers", "[render][drawing][layer][curve]")
{
    Drawing drawing;
    const EntityId ring =
        add(drawing, fem::geom::CircleEntity{.center = Vec3(0, 0, 0), .radius = 3.0});
    const EntityId line =
        add(drawing, fem::geom::LineEntity{.start = Vec3(5, -3, 0), .end = Vec3(5, 3, 0)});
    const Camera camera = topCamera(drawing);
    const DrawingPicker picker;
    const double angle = 0.65;
    const Vec2 onRing = toPixel(camera, Vec3(3 * std::cos(angle), 3 * std::sin(angle), 0));
    const Vec2 onLine = toPixel(camera, Vec3(5, 1, 0));

    SECTION("curves along their arc")
    {
        CHECK(picker.pick(drawing, camera, onRing + Vec2(2, 0), kTolerance) ==
              std::optional<EntityId>(ring));
        CHECK_FALSE(
            picker.pick(drawing, camera, toPixel(camera, Vec3(0, 0, 0)), kTolerance).has_value());
        // A window around the start point of the circle only is not all of it.
        const Vec2 a = toPixel(camera, Vec3(2.5, -0.5, 0));
        const Vec2 b = toPixel(camera, Vec3(3.5, 0.5, 0));
        const PickRect window{.from = a.cwiseMin(b), .to = a.cwiseMax(b)};
        CHECK(picker.pickRect(drawing, camera, window).empty());
        // Crossing, it is taken.
        const PickRect crossing{.from = Vec2(window.to.x(), window.from.y()),
                                .to = Vec2(window.from.x(), window.to.y())};
        CHECK(picker.pickRect(drawing, camera, crossing) == std::vector<EntityId>{ring});
        // All of it.
        const Vec2 c = toPixel(camera, Vec3(-3.5, -3.5, 0));
        const Vec2 d = toPixel(camera, Vec3(3.5, 3.5, 0));
        CHECK(picker.pickRect(drawing, camera, {.from = c.cwiseMin(d), .to = c.cwiseMax(d)}) ==
              std::vector<EntityId>{ring});
    }
    SECTION("hidden and locked layers")
    {
        auto added = fem::geom::addLayer(drawing, "beams", Color{.r = 255, .g = 0, .b = 0});
        REQUIRE(added.has_value());
        drawing.apply(*added);
        const fem::geom::LayerId beams = added->layersAdded.front().id;
        drawing.apply(fem::geom::assignLayer(drawing, std::vector<EntityId>{line}, beams));
        CHECK(picker.pick(drawing, camera, onLine, kTolerance) == std::optional<EntityId>(line));

        const fem::geom::Layer* layer = drawing.findLayer(beams);
        REQUIRE(layer != nullptr);
        fem::geom::Layer changed = *layer;
        changed.locked = true;
        auto locked = fem::geom::changeLayer(drawing, changed);
        REQUIRE(locked.has_value());
        drawing.apply(*locked);
        CHECK_FALSE(picker.pick(drawing, camera, onLine, kTolerance).has_value());

        changed.locked = false;
        changed.visible = false;
        auto hidden = fem::geom::changeLayer(drawing, changed);
        REQUIRE(hidden.has_value());
        drawing.apply(*hidden);
        CHECK_FALSE(picker.pick(drawing, camera, onLine, kTolerance).has_value());
        const PickRect all{.from = Vec2(0, 0), .to = Vec2(kWidth, kHeight)};
        CHECK(sorted(picker.pickRect(drawing, camera, all)) == std::vector<EntityId>{ring});
    }
}

// 016 T32, 017 T26: REQ-016-28, REQ-017-33 — the markers of a selected
// entity are its grips: what is marked is what can be dragged.
TEST_CASE("the markers of selected entities", "[render][drawing][curve]")
{
    const auto markers = [](fem::geom::EntityShape shape) {
        return detail::markersOf({.id = EntityId{1}, .shape = std::move(shape)});
    };
    CHECK(markers(fem::geom::PointEntity{.position = Vec3(1, 2, 3)}) ==
          std::vector<Vec3>{Vec3(1, 2, 3)});
    const auto line = markers(fem::geom::LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(2, 0, 0)});
    CHECK(line.size() == 3);
    CHECK(std::ranges::find(line, Vec3(1, 0, 0)) != line.end());
    // A circle: its center and its four quadrants.
    const auto circle = markers(fem::geom::CircleEntity{.center = Vec3(1, 1, 0), .radius = 2.0});
    CHECK(circle.size() == 5);
    CHECK(std::ranges::find(circle, Vec3(1, 1, 0)) != circle.end());
    const auto arc = markers(fem::geom::ArcEntity{.center = Vec3(0, 0, 0),
                                                  .radius = 1.0,
                                                  .startAngle = 0.0,
                                                  .endAngle = std::numbers::pi / 2.0});
    CHECK(arc.size() == 3);
    // An ellipse: its center and the four ends of its axes.
    CHECK(markers(fem::geom::EllipseEntity{
                      .center = Vec3(5, 0, 0), .majorAxis = Vec3(2, 0, 0), .ratio = 0.5})
              .size() == 5);
    // A spline: its control points without fit points.
    const std::vector<Vec3> control{Vec3(0, 0, 0), Vec3(1, 2, 0), Vec3(3, -1, 0), Vec3(4, 2, 0)};
    CHECK(markers(fem::geom::SplineEntity{.degree = 3,
                                          .controlPoints = control,
                                          .knots = {0, 0, 0, 0, 1, 1, 1, 1}}) == control);
}

// 016 T32: REQ-016-17 — a marker for each snap, all different, around the
// point.
TEST_CASE("the snap markers", "[render][drawing][snap]")
{
    using fem::geom::SnapMode;
    const std::array modes{SnapMode::Endpoint, SnapMode::Midpoint,      SnapMode::Intersection,
                           SnapMode::Center,   SnapMode::Perpendicular, SnapMode::Tangent,
                           SnapMode::Nearest};
    const QPointF center(100.0, 50.0);
    const double half = 5.0;
    std::vector<QPainterPath> paths;
    for (const SnapMode mode : modes) {
        CAPTURE(static_cast<int>(mode));
        const QPainterPath path = fem::render::snapMarkerPath(mode, center, half);
        CHECK_FALSE(path.isEmpty());
        const QRectF around(center.x() - half - 1e-9, center.y() - half - 1e-9, 2 * half + 2e-9,
                            2 * half + 2e-9);
        CHECK(around.contains(path.boundingRect()));
        for (const QPainterPath& other : paths) {
            CHECK_FALSE(other == path);
        }
        paths.push_back(path);
    }
}

// Feature 018, T24 (REQ-018-13): a dimension is drawn by its lines and its
// arrows, filled.
TEST_CASE("a dimension is drawn by its lines and its arrows", "[render][drawing]")
{
    fem::geom::DimensionEntity d{.kind = fem::geom::DimensionKind::Aligned,
                                 .origins = {Vec3(0, 0, 0), Vec3(100, 0, 0)},
                                 .line = Vec3(50, 20, 0),
                                 .anchors = {std::nullopt, std::nullopt}};
    fem::geom::refreshGraphics(d, fem::geom::DimStyle{});
    const fem::geom::Entity dimension{.id = EntityId{1}, .shape = d};
    CHECK(detail::straightEntity(dimension));
    const auto triangles = detail::trianglesOf(dimension);
    CHECK(triangles.size() == d.graphics.triangles.size());
    CHECK(triangles.size() >= 2);
    CHECK(triangles == d.graphics.triangles);
    const fem::geom::Entity line{
        .id = EntityId{2},
        .shape = fem::geom::LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)}};
    CHECK(detail::trianglesOf(line).empty());
}
