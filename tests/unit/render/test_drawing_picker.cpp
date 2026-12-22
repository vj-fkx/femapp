#include <fem/geom/curve.hpp>
#include <fem/geom/dimension.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/drawing_picker.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <vector>

using fem::geom::Drawing;
using fem::geom::EntityId;
using fem::geom::Vec3;
using fem::render::Camera;
using fem::render::DrawingPicker;
using fem::render::PickRect;
using fem::render::Vec2;

namespace {

constexpr int kWidth = 800;
constexpr int kHeight = 600;
constexpr double kTolerance = 5.0;

// A plane frame seen from above: two columns, a beam and a support point.
struct Frame
{
    Drawing drawing;
    EntityId left{};
    EntityId right{};
    EntityId beam{};
    EntityId support{};
};

void build(Frame& frame)
{
    Drawing& d = frame.drawing;
    frame.left = d.nextId();
    frame.right = d.nextId();
    frame.beam = d.nextId();
    frame.support = d.nextId();
    d.apply({.removed = {},
             .added = {
                 {.id = frame.left,
                  .shape = fem::geom::LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(0, 3, 0)}},
                 {.id = frame.right,
                  .shape = fem::geom::LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(4, 3, 0)}},
                 {.id = frame.beam,
                  .shape = fem::geom::PolylineEntity{.vertices = {Vec3(0, 3, 0), Vec3(2, 4, 0),
                                                                  Vec3(4, 3, 0)},
                                                     .closed = false}},
                 {.id = frame.support, .shape = fem::geom::PointEntity{.position = Vec3(2, -1, 0)}},
             }});
}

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

std::vector<EntityId> sorted(std::vector<EntityId> ids)
{
    std::ranges::sort(ids);
    return ids;
}

} // namespace

// REQ-005-25: clicks on lines, polyline pieces and points.
TEST_CASE("a click picks drawing entities within the tolerance", "[render][drawing]")
{
    Frame frame;
    build(frame);
    const Camera camera = topCamera(frame.drawing);
    const DrawingPicker picker;

    const Vec2 onLeft = toPixel(camera, Vec3(0, 1.5, 0));
    CHECK(picker.pick(frame.drawing, camera, onLeft + Vec2(3, 0), kTolerance) ==
          std::optional<EntityId>(frame.left));
    CHECK_FALSE(picker.pick(frame.drawing, camera, onLeft + Vec2(20, 0), kTolerance).has_value());

    const Vec2 onBeam = toPixel(camera, Vec3(3, 3.5, 0));
    CHECK(picker.pick(frame.drawing, camera, onBeam, kTolerance) ==
          std::optional<EntityId>(frame.beam));

    const Vec2 onSupport = toPixel(camera, Vec3(2, -1, 0));
    CHECK(picker.pick(frame.drawing, camera, onSupport + Vec2(2, 2), kTolerance) ==
          std::optional<EntityId>(frame.support));
}

// REQ-005-25: window and crossing.
TEST_CASE("window and crossing select drawing entities", "[render][drawing]")
{
    Frame frame;
    build(frame);
    const Camera camera = topCamera(frame.drawing);
    const DrawingPicker picker;

    // A rectangle around the left column and the support point, crossing the
    // beam.
    const Vec2 a = toPixel(camera, Vec3(-0.5, -1.5, 0));
    const Vec2 b = toPixel(camera, Vec3(2.5, 3.5, 0));
    const Vec2 low = a.cwiseMin(b);
    const Vec2 high = a.cwiseMax(b);

    const PickRect window{.from = low, .to = high};
    CHECK(sorted(picker.pickRect(frame.drawing, camera, window)) ==
          sorted({frame.left, frame.support}));

    const PickRect crossing{.from = Vec2(high.x(), low.y()), .to = Vec2(low.x(), high.y())};
    CHECK(sorted(picker.pickRect(frame.drawing, camera, crossing)) ==
          sorted({frame.left, frame.beam, frame.support}));
}

// Feature 017, T26 (design §4.5; REQ-017-14, 33): the ray of a pixel in both
// projections, the part of an entity a click picks through it, and the
// grips of the selection under the cursor.
TEST_CASE("the ray of a pixel goes through the point drawn there", "[render][drawing]")
{
    Frame frame;
    build(frame);
    for (const auto projection :
         {fem::render::Projection::Orthographic, fem::render::Projection::Perspective}) {
        Camera camera;
        camera.setViewportSize(kWidth, kHeight);
        camera.setProjection(projection);
        camera.setStandardView(fem::render::StandardView::Isometric);
        camera.fit({.min = Vec3(0, -1, 0), .max = Vec3(4, 4, 0)});
        const Vec3 world(3, 1, 0.5);
        const fem::geom::Ray ray = fem::render::rayAt(camera, toPixel(camera, world));
        CHECK(std::abs(ray.direction.norm() - 1.0) < 1e-12);
        // The distance from the point to the line of the ray.
        const Vec3 w = world - ray.origin;
        CHECK((w - w.dot(ray.direction) * ray.direction).norm() < 1e-6);
        CHECK(w.dot(ray.direction) > 0.0);
    }
}

TEST_CASE("a click picks the part of an entity through its ray", "[render][drawing]")
{
    Frame frame;
    build(frame);
    const Camera camera = topCamera(frame.drawing);
    const Vec2 pixel = toPixel(camera, Vec3(0, 2, 0));
    REQUIRE(DrawingPicker{}.pick(frame.drawing, camera, pixel, kTolerance) ==
            std::optional<EntityId>(frame.left));
    const fem::geom::Entity* left = frame.drawing.find(frame.left);
    REQUIRE(left != nullptr);
    const auto curve = fem::geom::curveOf(*left);
    REQUIRE(curve != nullptr);
    const double t = fem::geom::pickParameter(*curve, fem::render::rayAt(camera, pixel), 1e-9);
    CHECK((curve->point(t) - Vec3(0, 2, 0)).norm() < 1e-6);
}

TEST_CASE("a click on a grip of the selection, and off it", "[render][drawing]")
{
    Frame frame;
    build(frame);
    const Camera camera = topCamera(frame.drawing);
    const DrawingPicker picker;
    const std::vector selection{frame.left, frame.beam};
    // The middle of the left column is one of its grips.
    const auto mid = picker.gripAt(frame.drawing, selection, camera,
                                   toPixel(camera, Vec3(0, 1.5, 0)) + Vec2(2, 1), kTolerance);
    REQUIRE(mid.has_value());
    CHECK((mid.value_or(Vec3::Zero()) - Vec3(0, 1.5, 0)).norm() < 1e-12);
    // The vertex of the beam.
    CHECK(picker.gripAt(frame.drawing, selection, camera, toPixel(camera, Vec3(2, 4, 0)),
                        kTolerance) == std::optional<Vec3>(Vec3(2, 4, 0)));
    // Off the grips, on the line: none.
    CHECK_FALSE(
        picker
            .gripAt(frame.drawing, selection, camera, toPixel(camera, Vec3(0, 0.7, 0)), kTolerance)
            .has_value());
    // Not selected: none.
    CHECK_FALSE(picker
                    .gripAt(frame.drawing, std::vector{frame.beam}, camera,
                            toPixel(camera, Vec3(0, 1.5, 0)), kTolerance)
                    .has_value());
}

// Feature 018, T24 (REQ-018-15): a dimension is picked by its text, by its
// lines, by a window around all of it and by a crossing.
TEST_CASE("a dimension is picked by its text and its lines", "[render][drawing]")
{
    Drawing drawing;
    fem::geom::DimensionEntity d{.kind = fem::geom::DimensionKind::Aligned,
                                 .origins = {Vec3(0, 0, 0), Vec3(100, 0, 0)},
                                 .line = Vec3(50, 20, 0),
                                 .anchors = {std::nullopt, std::nullopt}};
    fem::geom::refreshGraphics(d, fem::geom::DimStyle{});
    const EntityId id = drawing.nextId();
    drawing.apply({.removed = {}, .added = {{.id = id, .shape = d}}});
    const auto& box = d.graphics.textBox;
    // Room around it.
    Camera camera;
    camera.setViewportSize(kWidth, kHeight);
    camera.setProjection(fem::render::Projection::Orthographic);
    camera.setStandardView(fem::render::StandardView::Top);
    camera.fit({.min = Vec3(-50, -50, 0), .max = Vec3(150, 80, 0)});
    const DrawingPicker picker;

    // Inside the box of the text, away from its strokes and lines.
    const Vec3 center = (box[0] + box[1] + box[2] + box[3]) / 4.0;
    CHECK(picker.pick(drawing, camera, toPixel(camera, center), 1.0) == id);
    // On a line of the dimension.
    const auto& [p, q] = d.graphics.lines.front();
    CHECK(picker.pick(drawing, camera, toPixel(camera, (p + q) / 2.0), kTolerance) == id);
    // Off it.
    CHECK_FALSE(picker.pick(drawing, camera, toPixel(camera, Vec3(50, -30, 0)), kTolerance));

    const auto rect = [&](const Vec3& a, const Vec3& b, bool crossing) {
        const Vec2 pa = toPixel(camera, a);
        const Vec2 pb = toPixel(camera, b);
        const Vec2 low = pa.cwiseMin(pb);
        const Vec2 high = pa.cwiseMax(pb);
        return crossing ? PickRect{.from = Vec2(high.x(), low.y()), .to = Vec2(low.x(), high.y())}
                        : PickRect{.from = low, .to = high};
    };
    CHECK(picker.pickRect(drawing, camera, rect(Vec3(-10, -10, 0), Vec3(110, 40, 0), false)) ==
          std::vector{id});
    // A window around the lines below the text leaves it out.
    CHECK(
        picker.pickRect(drawing, camera, rect(Vec3(-10, -10, 0), Vec3(110, 19, 0), false)).empty());
    // A crossing that only meets the box of the text.
    const Vec3 corner = box[2];
    CHECK(picker.pickRect(drawing, camera, rect(center, corner + Vec3(30, 30, 0), true)) ==
          std::vector{id});
}

namespace {

// Feature 019, T28 (REQ-019-22): the rectangle [0, 10] x [0, 6] with a
// round hole of radius 1.5 at (3, 3), and a point far off to fix the view.
struct Holed
{
    Drawing drawing;
    EntityId region{};
};

void build(Holed& h)
{
    using fem::geom::RegionEdge;
    const auto side = [](const Vec3& a, const Vec3& b) {
        return RegionEdge{.shape = fem::geom::LineEntity{.start = a, .end = b}, .reversed = false};
    };
    h.region = h.drawing.nextId();
    const EntityId far = h.drawing.nextId();
    h.drawing.apply(
        {.removed = {},
         .added = {
             {.id = h.region,
              .shape =
                  fem::geom::RegionEntity{
                      .normal = Vec3::UnitZ(),
                      .loops = {{side(Vec3(0, 0, 0), Vec3(10, 0, 0)),
                                 side(Vec3(10, 0, 0), Vec3(10, 6, 0)),
                                 side(Vec3(10, 6, 0), Vec3(0, 6, 0)),
                                 side(Vec3(0, 6, 0), Vec3(0, 0, 0))},
                                {RegionEdge{.shape =
                                                fem::geom::CircleEntity{.center = Vec3(3, 3, 0),
                                                                        .radius = 1.5},
                                            .reversed = true}}}}},
             {.id = far, .shape = fem::geom::PointEntity{.position = Vec3(20, 10, 0)}}}});
}

} // namespace

TEST_CASE("a region is picked by its edges and its interior, not its holes",
          "[render][picker][region]")
{
    Holed h;
    build(h);
    const Camera camera = topCamera(h.drawing);
    const DrawingPicker picker;
    const auto at = [&](const Vec3& p) {
        return picker.pick(h.drawing, camera, toPixel(camera, p), kTolerance);
    };
    CHECK(at(Vec3(7, 3, 0)) == h.region);       // the interior
    CHECK(at(Vec3(10, 2, 0)) == h.region);      // an edge
    CHECK(at(Vec3(4.5, 3, 0)) == h.region);     // the edge of the hole
    CHECK_FALSE(at(Vec3(3, 3, 0)).has_value()); // in the hole
    CHECK_FALSE(at(Vec3(14, 3, 0)).has_value());

    SECTION("the window takes it whole only")
    {
        const PickRect all{.from = toPixel(camera, Vec3(-1, 7, 0)),
                           .to = toPixel(camera, Vec3(11, -1, 0))};
        CHECK(picker.pickRect(h.drawing, camera, all) == std::vector{h.region});
        const PickRect half{.from = toPixel(camera, Vec3(-1, 7, 0)),
                            .to = toPixel(camera, Vec3(5, -1, 0))};
        CHECK(picker.pickRect(h.drawing, camera, half).empty());
    }
    SECTION("the crossing takes it by an edge, or from inside its interior")
    {
        // From right to left: a crossing.
        const PickRect edge{.from = toPixel(camera, Vec3(11, 3, 0)),
                            .to = toPixel(camera, Vec3(9, 2, 0))};
        CHECK(picker.pickRect(h.drawing, camera, edge) == std::vector{h.region});
        const PickRect inside{.from = toPixel(camera, Vec3(8, 4, 0)),
                              .to = toPixel(camera, Vec3(6, 2, 0))};
        CHECK(picker.pickRect(h.drawing, camera, inside) == std::vector{h.region});
        // Inside the hole, touching nothing.
        const PickRect hole{.from = toPixel(camera, Vec3(3.5, 3.5, 0)),
                            .to = toPixel(camera, Vec3(2.5, 2.5, 0))};
        CHECK(picker.pickRect(h.drawing, camera, hole).empty());
    }
}

namespace {

// Feature 019b (REQ-019b-19): seen from above, a block over another, a
// block beside them and a sphere.
struct Solids
{
    Drawing drawing;
    EntityId top{};
    EntityId under{};
    EntityId beside{};
    EntityId ball{};
};

void build(Solids& s)
{
    Drawing& d = s.drawing;
    const auto add = [&d](fem::geom::SolidResult<fem::geom::SolidEntity> made) {
        REQUIRE(made.has_value());
        const EntityId id = d.nextId();
        d.apply({.removed = {}, .added = {{.id = id, .shape = *made}}});
        return id;
    };
    const fem::geom::WorkPlane world;
    const double tol = d.tolerance();
    s.top = add(fem::geom::makeBox(world, Vec3(0, 0, 0), Vec3(2, 2, 2), tol));
    s.under = add(fem::geom::makeBox(world, Vec3(0, 0, -4), Vec3(2, 2, 2), tol));
    s.beside = add(fem::geom::makeBox(world, Vec3(5, 0, 0), Vec3(2, 2, 2), tol));
    s.ball = add(fem::geom::makeSphere(world, Vec3(11, 1, 0), 1.0, tol));
}

} // namespace

TEST_CASE("a solid is picked by its faces and its edges", "[render][picker][solid]")
{
    Solids s;
    build(s);
    const Camera camera = topCamera(s.drawing);
    const DrawingPicker picker;
    const auto at = [&](const Vec3& p) {
        return picker.pick(s.drawing, camera, toPixel(camera, p), kTolerance);
    };
    // The face in front, not the one behind it.
    CHECK(at(Vec3(1, 1, 0)) == s.top);
    CHECK(at(Vec3(6, 1, 0)) == s.beside);
    CHECK(at(Vec3(11, 1, 0)) == s.ball);
    // An edge, a pixel or two outside the block.
    const Vec2 edge = toPixel(camera, Vec3(6, 2, 2)) + Vec2(0, -2);
    CHECK(picker.pick(s.drawing, camera, edge, kTolerance) == s.beside);
    CHECK_FALSE(at(Vec3(3.5, 1, 0)).has_value());

    SECTION("in the Wireframe style, only by the edges")
    {
        s.drawing.setSolidSettings({.style = fem::geom::VisualStyle::Wireframe});
        CHECK_FALSE(at(Vec3(6, 1, 0)).has_value());
        CHECK(picker.pick(s.drawing, camera, edge, kTolerance) == s.beside);
    }
}

TEST_CASE("in the Wireframe style a sphere is picked by its isolines", "[render][picker][solid]")
{
    // REQ-019b-30 (T37): the sphere has no edges; seen from above, its
    // meridians meet at the pole, over its centre.
    Solids s;
    build(s);
    const Camera camera = topCamera(s.drawing);
    const DrawingPicker picker;
    const auto at = [&](const Vec3& p) {
        return picker.pick(s.drawing, camera, toPixel(camera, p), kTolerance);
    };
    const auto rect = [&](const Vec3& from, const Vec3& to) {
        return picker.pickRect(s.drawing, camera,
                               {.from = toPixel(camera, from), .to = toPixel(camera, to)});
    };
    fem::geom::SolidSettings settings{.style = fem::geom::VisualStyle::Wireframe};

    SECTION("with isolines")
    {
        settings.isolines = 4;
        s.drawing.setSolidSettings(settings);
        CHECK(at(Vec3(11, 1, 2)) == s.ball);
        CHECK(rect(Vec3(9.5, 2.5, 0), Vec3(12.5, -0.5, 0)) == std::vector{s.ball});
        CHECK(rect(Vec3(9.5, 2.5, 0), Vec3(11.2, -0.5, 0)).empty());
        CHECK(rect(Vec3(11.2, 1.2, 0), Vec3(10.8, 0.8, 0)) == std::vector{s.ball}); // crossing
    }
    SECTION("without them, nothing to pick")
    {
        settings.isolines = 0;
        s.drawing.setSolidSettings(settings);
        CHECK_FALSE(at(Vec3(11, 1, 2)).has_value());
        CHECK(rect(Vec3(11.2, 1.2, 0), Vec3(10.8, 0.8, 0)).empty());
    }
}

TEST_CASE("the window and the crossing take solids", "[render][picker][solid]")
{
    Solids s;
    build(s);
    const Camera camera = topCamera(s.drawing);
    const DrawingPicker picker;
    const auto rect = [&](const Vec3& from, const Vec3& to) {
        return picker.pickRect(s.drawing, camera,
                               {.from = toPixel(camera, from), .to = toPixel(camera, to)});
    };
    SECTION("the window takes them whole only")
    {
        CHECK(rect(Vec3(4.5, 2.5, 0), Vec3(7.5, -0.5, 0)) == std::vector{s.beside});
        CHECK(rect(Vec3(4.5, 2.5, 0), Vec3(6, -0.5, 0)).empty());
        CHECK(rect(Vec3(9.5, 2.5, 0), Vec3(12.5, -0.5, 0)) == std::vector{s.ball});
        // Half a sphere: its seam may be inside, its faces are not.
        CHECK(rect(Vec3(9.5, 2.5, 0), Vec3(11.2, -0.5, 0)).empty());
        CHECK(rect(Vec3(10.8, 2.5, 0), Vec3(12.5, -0.5, 0)).empty());
    }
    SECTION("the crossing takes them by an edge, a vertex or the centre")
    {
        // From right to left: crossings.
        CHECK(rect(Vec3(6.2, 2.5, 0), Vec3(5.8, 1.5, 0)) == std::vector{s.beside}); // an edge
        CHECK(rect(Vec3(7.5, 2.5, 0), Vec3(6.8, 1.8, 0)) == std::vector{s.beside}); // a vertex
        CHECK(rect(Vec3(6.5, 1.5, 0), Vec3(5.5, 0.5, 0)) == std::vector{s.beside}); // the face
        CHECK(sorted(rect(Vec3(1.5, 1.5, 0), Vec3(0.5, 0.5, 0))) ==
              sorted({s.top, s.under})); // both faces, one behind the other
        CHECK(rect(Vec3(4.5, 1.5, 0), Vec3(3.5, 0.5, 0)).empty());
        // In the Wireframe style, not by the centre.
        s.drawing.setSolidSettings({.style = fem::geom::VisualStyle::Wireframe});
        CHECK(rect(Vec3(6.5, 1.5, 0), Vec3(5.5, 0.5, 0)).empty());
        CHECK(rect(Vec3(6.2, 2.5, 0), Vec3(5.8, 1.5, 0)) == std::vector{s.beside});
    }
}

namespace {

// Feature 027 (REQ-027-09): seen from above, a flat plate 4 x 3 at z = 0
// (EDGESURF of four lines) and a half cylinder about y beside it.
struct Surfaces
{
    Drawing drawing;
    EntityId plate{};
    EntityId vault{};
};

void build(Surfaces& s)
{
    Drawing& d = s.drawing;
    const double tol = d.tolerance();
    const auto line = [](const Vec3& a, const Vec3& b) {
        return fem::geom::EntityShape(fem::geom::LineEntity{.start = a, .end = b});
    };
    const std::array<fem::geom::EntityShape, 4> sides{
        line(Vec3(0, 0, 0), Vec3(4, 0, 0)), line(Vec3(4, 0, 0), Vec3(4, 3, 0)),
        line(Vec3(4, 3, 0), Vec3(0, 3, 0)), line(Vec3(0, 3, 0), Vec3(0, 0, 0))};
    const auto plate = fem::geom::edgeSurface(sides, tol);
    REQUIRE(plate.has_value());
    const auto profile =
        fem::geom::surfaceProfileOf(fem::geom::ArcEntity{.center = Vec3(8, 0, 0),
                                                         .radius = 1.0,
                                                         .normal = Vec3::UnitY(),
                                                         .startAngle = 0.0,
                                                         .endAngle = std::numbers::pi},
                                    tol);
    REQUIRE(profile.has_value());
    const auto vault = fem::geom::extrudeSurface(*profile, Vec3(0, 3, 0), tol);
    REQUIRE(vault.has_value());
    s.plate = d.nextId();
    s.vault = d.nextId();
    d.apply({.removed = {},
             .added = {{.id = s.plate, .shape = *plate}, {.id = s.vault, .shape = *vault}}});
}

} // namespace

TEST_CASE("REQ-027-09: a surface is picked by its faces and its edges", "[render][picker][surface]")
{
    Surfaces s;
    build(s);
    const Camera camera = topCamera(s.drawing);
    const DrawingPicker picker;
    const auto at = [&](const Vec3& p) {
        return picker.pick(s.drawing, camera, toPixel(camera, p), kTolerance);
    };
    // The face, inside.
    CHECK(at(Vec3(2, 1.5, 0)) == s.plate);
    const fem::geom::Box& box =
        fem::geom::solidBox(std::get<fem::geom::SurfaceEntity>(s.drawing.find(s.vault)->shape));
    const Vec3 middle = 0.5 * (box.min + box.max);
    CHECK(at(Vec3(middle.x(), middle.y(), 0)) == s.vault);
    // An edge, a pixel or two outside the plate; nothing between them.
    const Vec2 edge = toPixel(camera, Vec3(2, 3, 0)) + Vec2(0, -2);
    CHECK(picker.pick(s.drawing, camera, edge, kTolerance) == s.plate);
    CHECK_FALSE(at(Vec3(5.5, 1.5, 0)).has_value());

    SECTION("in the Wireframe style, only by the edges")
    {
        s.drawing.setSolidSettings({.style = fem::geom::VisualStyle::Wireframe, .isolines = 0});
        CHECK_FALSE(at(Vec3(2, 1.5, 0)).has_value());
        CHECK(picker.pick(s.drawing, camera, edge, kTolerance) == s.plate);
    }
}

TEST_CASE("REQ-027-09: the window and the crossing take surfaces", "[render][picker][surface]")
{
    Surfaces s;
    build(s);
    const Camera camera = topCamera(s.drawing);
    const DrawingPicker picker;
    const auto rect = [&](const Vec3& from, const Vec3& to) {
        return picker.pickRect(s.drawing, camera,
                               {.from = toPixel(camera, from), .to = toPixel(camera, to)});
    };
    SECTION("the window takes them whole only")
    {
        CHECK(rect(Vec3(-0.5, 3.5, 0), Vec3(4.5, -0.5, 0)) == std::vector{s.plate});
        CHECK(rect(Vec3(-0.5, 3.5, 0), Vec3(2, -0.5, 0)).empty());
        CHECK(sorted(rect(Vec3(-0.5, 3.5, 0), Vec3(9.5, -0.5, 0))) == sorted({s.plate, s.vault}));
    }
    SECTION("the crossing takes them by an edge or the face")
    {
        CHECK(rect(Vec3(4.2, 2, 0), Vec3(3.8, 1, 0)) == std::vector{s.plate}); // an edge
        CHECK(rect(Vec3(2.5, 2, 0), Vec3(1.5, 1, 0)) == std::vector{s.plate}); // the face
        CHECK(sorted(rect(Vec3(9.5, 2, 0), Vec3(3.8, 1, 0))) == sorted({s.plate, s.vault}));
        CHECK(rect(Vec3(5.5, 2, 0), Vec3(5, 1, 0)).empty());
    }
}
