// Feature 026: the pick of the faces of solids (REQ-026-21).

#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/solid_face_pick.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <numbers>
#include <stdexcept>
#include <vector>

using fem::geom::Drawing;
using fem::geom::EntityId;
using fem::geom::Vec3;
using fem::render::Camera;
using fem::render::Projection;
using fem::render::SolidFacePick;
using fem::render::StandardView;
using fem::render::Vec2;

namespace {

constexpr int kWidth = 800;
constexpr int kHeight = 600;
const Vec2 kCentre(400, 300);

fem::geom::SolidEntity box(const Vec3& corner, const Vec3& size)
{
    auto made = fem::geom::makeBox(fem::geom::WorkPlane{}, corner, size, 1e-6);
    if (!made) {
        throw std::logic_error("no box");
    }
    return *made;
}

EntityId add(Drawing& drawing, const fem::geom::SolidEntity& solid)
{
    const EntityId id = drawing.nextId();
    drawing.apply({.removed = {}, .added = {{.id = id, .shape = solid}}});
    return id;
}

Camera looking(StandardView view, const Vec3& low, const Vec3& high,
               Projection projection = Projection::Perspective)
{
    Camera camera;
    camera.setViewportSize(kWidth, kHeight);
    camera.setProjection(projection);
    camera.setStandardView(view);
    camera.fit({.min = low, .max = high});
    return camera;
}

// The only face of the solid with all of its points at `value` along `axis`.
int faceAt(const fem::geom::SolidEntity& solid, int axis, double value)
{
    int found = -1;
    for (int f = 0; f < 64; ++f) {
        const std::vector<Eigen::Vector3d> points = fem::render::solidFaceTriangles(solid, f);
        bool all = !points.empty();
        for (const Eigen::Vector3d& p : points) {
            all = all && std::abs(p(axis) - value) < 1e-9;
        }
        if (all) {
            REQUIRE(found < 0);
            found = f;
        }
    }
    REQUIRE(found >= 0);
    return found;
}

double areaOf(const std::vector<Eigen::Vector3d>& triangles)
{
    double area = 0.0;
    for (std::size_t k = 0; k + 2 < triangles.size(); k += 3) {
        area +=
            0.5 * (triangles[k + 1] - triangles[k]).cross(triangles[k + 2] - triangles[k]).norm();
    }
    return area;
}

} // namespace

TEST_CASE("the triangles of a face of a solid cover it", "[render][solid_face_pick]")
{
    const auto solid = box(Vec3(1, 2, 3), Vec3(4, 2, 3));
    // The areas of the pairs of faces across x, y and z.
    for (const double end : {0.0, 1.0}) {
        CHECK(std::abs(areaOf(fem::render::solidFaceTriangles(
                           solid, faceAt(solid, 0, 1.0 + (4.0 * end)))) -
                       6.0) < 1e-9);
        CHECK(std::abs(areaOf(fem::render::solidFaceTriangles(
                           solid, faceAt(solid, 1, 2.0 + (2.0 * end)))) -
                       12.0) < 1e-9);
        CHECK(std::abs(areaOf(fem::render::solidFaceTriangles(
                           solid, faceAt(solid, 2, 3.0 + (3.0 * end)))) -
                       8.0) < 1e-9);
    }
    // Six faces and no more.
    CHECK_FALSE(fem::render::solidFaceTriangles(solid, 5).empty());
    CHECK(fem::render::solidFaceTriangles(solid, 6).empty());
    CHECK(fem::render::solidFaceTriangles(solid, -1).empty());

    // The three faces of a cylinder of radius 1 and height 2: 2 pi and 4 pi.
    const auto cylinder =
        fem::geom::makeCylinder(Vec3::Zero(), Vec3(0, 0, 2), 1.0, Vec3::UnitX(), 1e-6);
    REQUIRE(cylinder.has_value());
    double total = 0.0;
    for (int f = 0; f < 3; ++f) {
        total += areaOf(fem::render::solidFaceTriangles(*cylinder, f));
    }
    CHECK(fem::render::solidFaceTriangles(*cylinder, 3).empty());
    CHECK(std::abs(total / (6.0 * std::numbers::pi) - 1.0) < 0.02);
}

TEST_CASE("the face of a box under the cursor", "[render][solid_face_pick]")
{
    Drawing drawing;
    const auto solid = box(Vec3::Zero(), Vec3(4, 2, 3));
    const EntityId id = add(drawing, solid);
    struct Case
    {
        StandardView view;
        int axis;
        double value;
    };
    // The viewer is at -y in the front view, at +x in the right one.
    for (const Case& c : {Case{.view = StandardView::Top, .axis = 2, .value = 3.0},
                          Case{.view = StandardView::Bottom, .axis = 2, .value = 0.0},
                          Case{.view = StandardView::Front, .axis = 1, .value = 0.0},
                          Case{.view = StandardView::Back, .axis = 1, .value = 2.0},
                          Case{.view = StandardView::Left, .axis = 0, .value = 0.0},
                          Case{.view = StandardView::Right, .axis = 0, .value = 4.0}}) {
        INFO("axis " << c.axis << " at " << c.value);
        for (const Projection projection : {Projection::Perspective, Projection::Orthographic}) {
            const Camera camera = looking(c.view, Vec3::Zero(), Vec3(4, 2, 3), projection);
            CHECK(fem::render::pickSolidFace(drawing, camera, kCentre) ==
                  SolidFacePick{.solid = id, .face = faceAt(solid, c.axis, c.value)});
            // Off the box: nothing.
            CHECK_FALSE(fem::render::pickSolidFace(drawing, camera, Vec2(2, 2)).has_value());
        }
    }
}

TEST_CASE("the nearest solid is picked, and none on a hidden layer", "[render][solid_face_pick]")
{
    Drawing drawing;
    const auto low = box(Vec3::Zero(), Vec3(4, 4, 1));
    const auto high = box(Vec3(0, 0, 5), Vec3(4, 4, 1));
    const EntityId lowId = add(drawing, low);
    // The upper one on a layer of its own.
    const auto edited = fem::geom::addLayer(drawing, "upper", fem::geom::Color{});
    REQUIRE(edited.has_value());
    fem::geom::DrawingEdit edit = *edited;
    REQUIRE(edit.layersAdded.size() == 1);
    const fem::geom::Layer layer = edit.layersAdded.front();
    const EntityId highId = drawing.nextId();
    edit.added = {{.id = highId, .shape = high, .layer = layer.id}};
    drawing.apply(edit);

    const Camera camera = looking(StandardView::Top, Vec3::Zero(), Vec3(4, 4, 6));
    CHECK(fem::render::pickSolidFace(drawing, camera, kCentre) ==
          SolidFacePick{.solid = highId, .face = faceAt(high, 2, 6.0)});

    fem::geom::Layer hidden = layer;
    hidden.visible = false;
    fem::geom::DrawingEdit hide;
    hide.layersRemoved = {layer};
    hide.layersAdded = {hidden};
    drawing.apply(hide);
    CHECK(fem::render::pickSolidFace(drawing, camera, kCentre) ==
          SolidFacePick{.solid = lowId, .face = faceAt(low, 2, 1.0)});
}

TEST_CASE("REQ-027-09: the faces of a surface are picked too", "[render][solid_face_pick][surface]")
{
    // A plate 4 x 4 at z = 2 (EDGESURF of four lines) over a box 4 x 4 x 1.
    Drawing drawing;
    const auto line = [](const Vec3& a, const Vec3& b) {
        return fem::geom::EntityShape(fem::geom::LineEntity{.start = a, .end = b});
    };
    const std::array<fem::geom::EntityShape, 4> sides{
        line(Vec3(0, 0, 2), Vec3(4, 0, 2)), line(Vec3(4, 0, 2), Vec3(4, 4, 2)),
        line(Vec3(4, 4, 2), Vec3(0, 4, 2)), line(Vec3(0, 4, 2), Vec3(0, 0, 2))};
    const auto plate = fem::geom::edgeSurface(sides, 1e-6);
    REQUIRE(plate.has_value());
    const auto low = box(Vec3::Zero(), Vec3(4, 4, 1));
    const EntityId lowId = add(drawing, low);
    const EntityId plateId = drawing.nextId();
    drawing.apply({.removed = {}, .added = {{.id = plateId, .shape = *plate}}});

    // From above the plate hides the box; from below the box is nearer.
    const Camera top = looking(StandardView::Top, Vec3::Zero(), Vec3(4, 4, 2));
    CHECK(fem::render::pickSolidFace(drawing, top, kCentre) ==
          SolidFacePick{.solid = plateId, .face = 0});
    const Camera bottom = looking(StandardView::Bottom, Vec3::Zero(), Vec3(4, 4, 2));
    CHECK(fem::render::pickSolidFace(drawing, bottom, kCentre) ==
          SolidFacePick{.solid = lowId, .face = faceAt(low, 2, 0.0)});

    // Without the box, the plate from below too: it has two sides.
    const fem::geom::Entity lowEntity = *drawing.find(lowId);
    drawing.apply({.removed = {lowEntity}, .added = {}});
    CHECK(fem::render::pickSolidFace(drawing, bottom, kCentre) ==
          SolidFacePick{.solid = plateId, .face = 0});
}
