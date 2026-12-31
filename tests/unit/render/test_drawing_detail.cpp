// 016 T31: REQ-016-25, 30 — the level of detail of the curves, their colors
// and the picking on layers (design 016 §5.7).

#include "drawing_detail.hpp"
#include "selection_overlay.hpp"

#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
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
#include <cstdint>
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

namespace {

// Feature 019: the rectangle [0, 4] x [0, 2] with a hole of radius 0.5 at
// (1, 1), turned to face +Z.
fem::geom::Entity holedRegion()
{
    using fem::geom::LineEntity;
    using fem::geom::RegionEdge;
    const auto line = [](const Vec3& a, const Vec3& b) {
        return RegionEdge{.shape = LineEntity{.start = a, .end = b}, .reversed = false};
    };
    return {.id = EntityId{7},
            .shape = fem::geom::RegionEntity{
                .normal = Vec3::UnitZ(),
                .loops = {{line(Vec3(0, 0, 0), Vec3(4, 0, 0)), line(Vec3(4, 0, 0), Vec3(4, 2, 0)),
                           line(Vec3(4, 2, 0), Vec3(0, 2, 0)), line(Vec3(0, 2, 0), Vec3(0, 0, 0))},
                          {RegionEdge{.shape = fem::geom::CircleEntity{.center = Vec3(1, 1, 0),
                                                                       .radius = 0.5},
                                      .reversed = true}}}}};
}

} // namespace

TEST_CASE("the fill and the edges of a region with a hole", "[render][drawing][region]")
{
    // REQ-019-21 (design §5.6).
    const fem::geom::Entity region = holedRegion();
    CHECK_FALSE(fem::render::detail::straightEntity(region));
    const auto boxOf = fem::render::detail::regionBox(region);
    REQUIRE(boxOf.has_value());
    const fem::geom::Box box = boxOf.value_or(fem::geom::Box{});
    CHECK((box.min - Vec3(0, 0, 0)).norm() < 1e-9);
    CHECK((box.max - Vec3(4, 2, 0)).norm() < 1e-9);

    // The triangles cover the region less its hole, each facing +Z, none
    // inside the hole.
    const auto triangles = fem::render::detail::fillOf(region);
    REQUIRE_FALSE(triangles.empty());
    double area = 0.0;
    for (const auto& t : triangles) {
        const double a = 0.5 * (t[1] - t[0]).cross(t[2] - t[0]).z();
        CHECK(a >= 0.0);
        area += a;
        const Vec3 c = (t[0] + t[1] + t[2]) / 3.0;
        CHECK((c - Vec3(1, 1, 0)).norm() > 0.5 - 1e-3 * box.max.norm());
    }
    const double sag = fem::render::detail::kRelativeSag * (box.max - box.min).norm();
    CHECK(std::abs(area - (8.0 - std::numbers::pi / 4.0)) < sag * (12.0 + std::numbers::pi));
    // The edges: the lines and the circle of the hole, as chords.
    const auto segments = fem::geom::segmentsOf(region, sag);
    CHECK(segments.size() > 4);
    // A selected region is marked at its centroid, its grip.
    const auto markers = fem::render::detail::markersOf(region);
    REQUIRE(markers.size() == 1);
    CHECK((markers[0] - fem::geom::regionCentroid(std::get<fem::geom::RegionEntity>(region.shape)))
              .norm() < 1e-12);
    // Other entities have no fill.
    CHECK(fem::render::detail::fillOf(
              {.id = EntityId{1},
               .shape = fem::geom::CircleEntity{.center = Vec3::Zero(), .radius = 1.0}})
              .empty());
}

TEST_CASE("the faces and the edges of a solid, in both styles", "[render][drawing][solid]")
{
    // REQ-019b-18 (design §5.7).
    namespace geom = fem::geom;
    const auto made = geom::makeBox(geom::WorkPlane{}, Vec3(1, 2, 3), Vec3(4, 2, 1), 1e-9);
    REQUIRE(made.has_value());
    const geom::Entity box{.id = EntityId{7}, .shape = *made};
    CHECK_FALSE(detail::straightEntity(box));

    // The box of its edges is the box of the solid.
    const auto edges = detail::edgesBox(box);
    REQUIRE(edges.has_value());
    CHECK((edges.value_or(geom::Box{}).min - Vec3(1, 2, 3)).norm() < 1e-9);
    CHECK((edges.value_or(geom::Box{}).max - Vec3(5, 4, 4)).norm() < 1e-9);

    // Its twelve edges, one chord each, under its id.
    const auto segments = detail::drawnSegments(box, std::nullopt);
    REQUIRE(segments.size() == 12);
    for (const geom::Segment& segment : segments) {
        CHECK(segment.entity == box.id);
        const double length = (segment.b - segment.a).norm();
        CHECK((std::abs(length - 4.0) < 1e-9 || std::abs(length - 2.0) < 1e-9 ||
               std::abs(length - 1.0) < 1e-9));
    }
    // A cylinder's circles as chords, finer with a smaller sag.
    const auto cylinder = geom::makeCylinder(Vec3::Zero(), Vec3(0, 0, 2), 1.0, Vec3::UnitX(), 1e-9);
    REQUIRE(cylinder.has_value());
    const geom::Entity round{.id = EntityId{8}, .shape = *cylinder};
    const auto coarse = detail::drawnSegments(round, 1e-2);
    const auto fine = detail::drawnSegments(round, 1e-4);
    CHECK(coarse.size() > 8);
    CHECK(fine.size() > coarse.size());
    for (const geom::Segment& segment : fine) {
        // Every edge of the cylinder (its two circles and its seam) is on it.
        CHECK(std::abs(std::hypot(segment.a.x(), segment.a.y()) - 1.0) < 1e-6);
        CHECK(std::abs(std::hypot(segment.b.x(), segment.b.y()) - 1.0) < 1e-6);
    }

    // REQ-019b-30 (T37): a sphere has no edges, only its isolines, all on it.
    const auto sphere = geom::makeSphere(geom::WorkPlane{}, Vec3(0, 0, 0), 2.0, 1e-9);
    REQUIRE(sphere.has_value());
    const geom::Entity ball{.id = EntityId{9}, .shape = *sphere};
    CHECK(detail::drawnSegments(ball, 1e-3).empty());
    CHECK(detail::drawnSegments(ball, 1e-3, 0).empty());
    const auto isolines = detail::drawnSegments(ball, 1e-3, 4);
    CHECK(isolines.size() > 8);
    CHECK(detail::drawnSegments(ball, 1e-3, 8).size() > isolines.size());
    for (const geom::Segment& segment : isolines) {
        CHECK(segment.entity == ball.id);
        CHECK(std::abs(segment.a.norm() - 2.0) < 1e-6);
        CHECK(std::abs(segment.b.norm() - 2.0) < 1e-6);
    }
    // The block has no curved face: the same twelve edges.
    CHECK(detail::drawnSegments(box, std::nullopt, 4).size() == 12);

    // Shaded: the triangles of its faces relative to the origin, a normal
    // per vertex, in its color with the flags.
    const Vec3 origin(1, 1, 1);
    const std::uint32_t color = 0x01102030U;
    detail::FaceBatch batch;
    batch.add(box, origin, color, geom::VisualStyle::ShadedWithEdges);
    const geom::SolidMesh& mesh = geom::solidMesh(std::get<geom::SolidEntity>(box.shape));
    REQUIRE(batch.vertices.size() == mesh.positions.size());
    REQUIRE(batch.indices.size() == 36); // two triangles a face
    double area = 0.0;
    for (std::size_t t = 0; t < batch.indices.size(); t += 3) {
        std::array<Vec3, 3> corners{};
        for (std::size_t k = 0; k < 3; ++k) {
            const std::uint32_t i = batch.indices[t + k];
            REQUIRE(i < batch.vertices.size());
            const auto& p = batch.vertices[i].position;
            corners.at(k) = Vec3(p[0], p[1], p[2]) + origin;
        }
        const Vec3 normal = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
        area += 0.5 * normal.norm();
        // Outward: the normal of the vertex and of the triangle agree.
        const auto& n = batch.vertices[batch.indices[t]].normal;
        CHECK(normal.dot(Vec3(n[0], n[1], n[2])) > 0.0);
    }
    CHECK(std::abs(area - 2.0 * (4 * 2 + 4 * 1 + 2 * 1)) < 1e-4);
    for (const detail::FaceVertex& v : batch.vertices) {
        CHECK(v.color == color);
        CHECK(std::abs(Vec3(v.normal[0], v.normal[1], v.normal[2]).norm() - 1.0) < 1e-5);
    }
    // A second solid comes after the first, its indices moved.
    batch.add(round, origin, color, geom::VisualStyle::ShadedWithEdges);
    CHECK(batch.indices.size() > 36);
    const std::uint32_t lowest =
        *std::ranges::min_element(batch.indices.begin() + 36, batch.indices.end());
    CHECK(lowest == mesh.positions.size());

    // Wireframe: no faces; the edges stay. Other entities have no faces.
    detail::FaceBatch wire;
    wire.add(box, origin, color, geom::VisualStyle::Wireframe);
    wire.add(
        {.id = EntityId{9}, .shape = geom::CircleEntity{.center = Vec3::Zero(), .radius = 1.0}},
        origin, color, geom::VisualStyle::ShadedWithEdges);
    CHECK(wire.vertices.empty());
    CHECK(wire.indices.empty());

    // A selected solid is marked at its centroid, its grip.
    const auto markers = detail::markersOf(box);
    REQUIRE(markers.size() == 1);
    CHECK((markers[0] - Vec3(3, 3, 3.5)).norm() < 1e-9);
}

TEST_CASE("REQ-027-08: the faces, edges and isolines of a surface", "[render][drawing][surface]")
{
    namespace geom = fem::geom;
    // A half cylinder of radius 1 about y, 3 long: one curved face, open.
    const auto profile = geom::surfaceProfileOf(geom::ArcEntity{.center = Vec3::Zero(),
                                                                .radius = 1.0,
                                                                .normal = Vec3::UnitY(),
                                                                .startAngle = 0.0,
                                                                .endAngle = std::numbers::pi},
                                                1e-9);
    REQUIRE(profile.has_value());
    const auto made = geom::extrudeSurface(*profile, Vec3(0, 3, 0), 1e-9);
    REQUIRE(made.has_value());
    const geom::Entity vault{.id = EntityId{11}, .shape = *made};
    CHECK_FALSE(detail::straightEntity(vault));

    // The box of its edges is the box of the surface.
    const auto box = detail::edgesBox(vault);
    REQUIRE(box.has_value());
    const geom::Box& own = geom::solidBox(*made);
    CHECK((box.value_or(geom::Box{}).min - own.min).norm() < 1e-9);
    CHECK((box.value_or(geom::Box{}).max - own.max).norm() < 1e-9);
    CHECK(std::abs(own.max.y() - own.min.y() - 3.0) < 1e-6);

    // Its edges (two arcs and two lines), all on the cylinder, under its id.
    const auto edges = detail::drawnSegments(vault, 1e-3);
    CHECK(edges.size() > 4);
    for (const geom::Segment& segment : edges) {
        CHECK(segment.entity == vault.id);
        CHECK(std::abs(std::hypot(segment.a.x(), segment.a.z()) - 1.0) < 1e-6);
        CHECK(std::abs(std::hypot(segment.b.x(), segment.b.z()) - 1.0) < 1e-6);
    }
    // Its curved face has isolines, also on it.
    const auto withIsolines = detail::drawnSegments(vault, 1e-3, 4);
    CHECK(withIsolines.size() > edges.size());
    for (const geom::Segment& segment : withIsolines) {
        CHECK(std::abs(std::hypot(segment.a.x(), segment.a.z()) - 1.0) < 1e-6);
    }

    // Shaded: its triangles, half the side of the cylinder, in its color.
    const Vec3 origin(0, 1, 0);
    const std::uint32_t color = 0x01405060U;
    detail::FaceBatch batch;
    batch.add(vault, origin, color, geom::VisualStyle::ShadedWithEdges);
    const geom::SolidMesh& mesh = geom::solidMesh(*made);
    REQUIRE(batch.vertices.size() == mesh.positions.size());
    REQUIRE(batch.indices.size() == mesh.indices.size());
    REQUIRE_FALSE(batch.indices.empty());
    double area = 0.0;
    for (std::size_t t = 0; t < batch.indices.size(); t += 3) {
        std::array<Vec3, 3> corners{};
        for (std::size_t k = 0; k < 3; ++k) {
            const auto& p = batch.vertices[batch.indices[t + k]].position;
            corners.at(k) = Vec3(p[0], p[1], p[2]) + origin;
        }
        area += 0.5 * (corners[1] - corners[0]).cross(corners[2] - corners[0]).norm();
    }
    CHECK(std::abs(area / (3.0 * std::numbers::pi) - 1.0) < 0.02);
    for (const detail::FaceVertex& v : batch.vertices) {
        CHECK(v.color == color);
    }
    // Wireframe: no faces.
    detail::FaceBatch wire;
    wire.add(vault, origin, color, geom::VisualStyle::Wireframe);
    CHECK(wire.indices.empty());

    // A selected surface is marked at its centroid, its grip.
    const auto markers = detail::markersOf(vault);
    REQUIRE(markers.size() == 1);
    CHECK((markers[0] - geom::surfaceSummary(*made).centroid).norm() < 1e-6);
}

namespace {

Camera iconCamera()
{
    Camera camera;
    camera.setViewportSize(800, 600);
    camera.setProjection(fem::render::Projection::Orthographic);
    camera.setStandardView(fem::render::StandardView::Top);
    camera.fit({.min = Vec3(-10, -10, 0), .max = Vec3(10, 10, 0)});
    return camera;
}

fem::render::Vec2 screenOf(const Camera& camera, const Vec3& p)
{
    const Eigen::Vector4d clip = camera.projectionMatrix() * camera.viewMatrix() * p.homogeneous();
    return {(clip.x() / clip.w() + 1.0) * 400.0, (1.0 - clip.y() / clip.w()) * 300.0};
}

} // namespace

TEST_CASE("the UCS icon, at the origin or in the corner", "[render][drawing][ucs]")
{
    // REQ-019-09 (design §5.10).
    using fem::render::detail::kUcsIconPx;
    const Camera camera = iconCamera();

    SECTION("the World, its origin on the screen: there, with the W")
    {
        const auto icon = fem::render::detail::ucsIcon(camera, fem::geom::Ucs{}, true);
        CHECK(icon.atOrigin);
        CHECK(icon.anchor == Vec3::Zero());
        REQUIRE(icon.lines.size() >= 3);
        // X to the right and Y up on the screen, 60 pixels long.
        const auto o = screenOf(camera, icon.lines[0].a);
        const fem::render::Vec2 x = screenOf(camera, icon.lines[0].b) - o;
        const fem::render::Vec2 y = screenOf(camera, icon.lines[1].b) - o;
        CHECK(std::abs(x.x() - kUcsIconPx) < 1e-6);
        CHECK(std::abs(x.y()) < 1e-6);
        CHECK(std::abs(y.x()) < 1e-6);
        CHECK(std::abs(y.y() + kUcsIconPx) < 1e-6);
        // Z toward the eye: a point on the screen.
        CHECK((screenOf(camera, icon.lines[2].b) - o).norm() < 1e-6);
        // X, Y, Z and W: 2 + 3 + 3 + 4 strokes.
        CHECK(icon.letterLines == 12);
        const auto plain = fem::render::detail::ucsIcon(camera, fem::geom::Ucs{}, false);
        CHECK(plain.letterLines == 8);
    }
    SECTION("an origin off the screen, or near its edge: the lower right corner")
    {
        for (const Vec3& origin : {Vec3(50, 0, 0), Vec3(-13, 0, 0)}) {
            const fem::geom::Ucs ucs{.origin = origin};
            const auto icon = fem::render::detail::ucsIcon(camera, ucs, false);
            CHECK_FALSE(icon.atOrigin);
            const auto at = screenOf(camera, icon.anchor);
            CHECK(at.x() > 800.0 - 2.0 * kUcsIconPx);
            CHECK(at.y() > 600.0 - 2.0 * kUcsIconPx);
            CHECK(at.x() + kUcsIconPx < 800.0);
            CHECK(at.y() < 600.0);
        }
    }
    SECTION("the axes along those of a turned UCS, as they project")
    {
        const double c = std::cos(0.4);
        const double s = std::sin(0.4);
        const fem::geom::Ucs ucs{.origin = Vec3(1, 1, 0), .x = Vec3(c, s, 0), .y = Vec3(-s, c, 0)};
        const auto icon = fem::render::detail::ucsIcon(camera, ucs, false);
        CHECK(icon.atOrigin);
        const auto o = screenOf(camera, icon.lines[0].a);
        const fem::render::Vec2 x = (screenOf(camera, icon.lines[0].b) - o).normalized();
        // Screen y points down.
        CHECK(std::abs(x.x() - c) < 1e-9);
        CHECK(std::abs(x.y() + s) < 1e-9);
        CHECK(icon.lines[0].color.r > icon.lines[0].color.g);
        CHECK(icon.lines[2].color.b > icon.lines[2].color.r);
    }
}
