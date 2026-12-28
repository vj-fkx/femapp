// Feature 024 (design §5.4; REQ-024-10): the region edge nearest to the
// cursor.

#include <fem/geom/drawing.hpp>
#include <fem/geom/face_geometry.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/region_edge_pick.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

using fem::geom::Drawing;
using fem::geom::EntityId;
using fem::geom::RegionEdge;
using fem::geom::Vec3;
using fem::render::Camera;
using fem::render::RegionEdgePick;
using fem::render::Vec2;

namespace {

constexpr int kWidth = 800;
constexpr int kHeight = 600;

// bugprone-unchecked-optional-access does not see through Catch2's REQUIRE.
template <typename T>
const T& checked(const std::optional<T>& value)
{
    if (!value.has_value()) {
        throw std::logic_error("the optional is empty");
    }
    return *value;
}

// A 10 x 6 rectangle with a circular hole of radius 1.5 at (3, 3).
struct Holed
{
    Drawing drawing;
    EntityId region{};
};

void build(Holed& h)
{
    const auto side = [](const Vec3& a, const Vec3& b) {
        return RegionEdge{.shape = fem::geom::LineEntity{.start = a, .end = b}, .reversed = false};
    };
    h.region = h.drawing.nextId();
    h.drawing.apply(
        {.removed = {},
         .added = {
             {.id = h.region,
              .shape = fem::geom::RegionEntity{
                  .normal = Vec3::UnitZ(),
                  .loops = {
                      {side(Vec3(0, 0, 0), Vec3(10, 0, 0)), side(Vec3(10, 0, 0), Vec3(10, 6, 0)),
                       side(Vec3(10, 6, 0), Vec3(0, 6, 0)), side(Vec3(0, 6, 0), Vec3(0, 0, 0))},
                      {RegionEdge{
                          .shape = fem::geom::CircleEntity{.center = Vec3(3, 3, 0), .radius = 1.5},
                          .reversed = true}}}}}}});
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

} // namespace

TEST_CASE("the region edge nearest to the cursor is picked", "[plane][region_edge_pick]")
{
    Holed h;
    build(h);
    const Camera camera = topCamera(h.drawing);
    const auto at = [&](const Vec3& p, Vec2 shift = Vec2::Zero()) {
        return fem::render::pickRegionEdge(h.drawing, camera, toPixel(camera, p) + shift);
    };
    const auto edge = [&](int loop, int e) {
        return RegionEdgePick{.region = h.region, .loop = loop, .edge = e};
    };
    CHECK(checked(at(Vec3(5, 0, 0))) == edge(0, 0));
    CHECK(checked(at(Vec3(10, 3, 0))) == edge(0, 1));
    CHECK(checked(at(Vec3(5, 6, 0))) == edge(0, 2));
    CHECK(checked(at(Vec3(0, 4, 0))) == edge(0, 3));
    CHECK(checked(at(Vec3(4.5, 3, 0))) == edge(1, 0));           // the hole
    CHECK(checked(at(Vec3(5, 0, 0), Vec2(0, 4))) == edge(0, 0)); // within 6 px

    // Out of the tolerance: nothing.
    CHECK_FALSE(at(Vec3(5, 0, 0), Vec2(0, 20)).has_value());
    CHECK_FALSE(at(Vec3(7, 3, 0)).has_value());
    CHECK_FALSE(at(Vec3(3, 3, 0)).has_value());

    // Only among the regions asked for.
    const std::vector<EntityId> others{EntityId{static_cast<std::uint64_t>(h.region) + 100}};
    CHECK_FALSE(
        fem::render::pickRegionEdge(h.drawing, camera, toPixel(camera, Vec3(5, 0, 0)), 6.0, others)
            .has_value());
}

TEST_CASE("the points of a region edge follow its curve", "[plane][region_edge_pick]")
{
    Holed h;
    build(h);
    const auto line =
        fem::render::regionEdgePoints(h.drawing, {.region = h.region, .loop = 0, .edge = 1});
    REQUIRE(line.size() >= 2);
    CHECK((line.front() - Vec3(10, 0, 0)).norm() < 1e-9);
    CHECK((line.back() - Vec3(10, 6, 0)).norm() < 1e-9);

    const auto circle =
        fem::render::regionEdgePoints(h.drawing, {.region = h.region, .loop = 1, .edge = 0});
    REQUIRE(circle.size() > 8);
    for (const Vec3& p : circle) {
        CHECK(std::abs((p - Vec3(3, 3, 0)).norm() - 1.5) < 1e-9);
    }
    CHECK(fem::render::regionEdgePoints(h.drawing, {.region = h.region, .loop = 2, .edge = 0})
              .empty());
    CHECK(fem::render::regionEdgePoints(h.drawing, {.region = h.region, .loop = 0, .edge = 4})
              .empty());
}

namespace {

// The vertical wall over the segment (0, y, 0) to (4, y, 0), 3 high.
EntityId addWall(Drawing& drawing, double y)
{
    const auto profile = fem::geom::surfaceProfileOf(
        fem::geom::LineEntity{.start = Vec3(0, y, 0), .end = Vec3(4, y, 0)}, 1e-6);
    REQUIRE(profile.has_value());
    auto surface = fem::geom::extrudeSurface(*profile, Vec3(0, 0, 3), 1e-6);
    REQUIRE(surface.has_value());
    const EntityId id = drawing.nextId();
    drawing.apply({.removed = {}, .added = {{.id = id, .shape = std::move(*surface)}}});
    return id;
}

// The edge of `surface` whose points all have z = `z`; -1 without one.
int edgeAtHeight(const Drawing& drawing, EntityId surface, double z)
{
    for (int e = 0;; ++e) {
        const auto points =
            fem::render::surfaceEdgePoints(drawing, {.surface = surface, .edge = e});
        if (points.empty()) {
            return -1;
        }
        bool all = true;
        for (const Vec3& p : points) {
            all = all && std::abs(p.z() - z) < 1e-9;
        }
        if (all) {
            return e;
        }
    }
}

} // namespace

TEST_CASE("REQ-035-06: the edge of a surface nearest to the cursor", "[shell][region_edge_pick]")
{
    using fem::render::SurfaceEdgePick;
    Drawing drawing;
    const EntityId front = addWall(drawing, 0.0);
    const EntityId back = addWall(drawing, 5.0);
    Camera camera;
    camera.setViewportSize(kWidth, kHeight);
    camera.setProjection(fem::render::Projection::Orthographic);
    camera.setStandardView(fem::render::StandardView::Front);
    const auto box = drawing.bounds().value_or(fem::geom::Box{});
    camera.fit({.min = box.min, .max = box.max});
    const int top = edgeAtHeight(drawing, front, 3.0);
    const int bottom = edgeAtHeight(drawing, front, 0.0);
    REQUIRE(top >= 0);
    REQUIRE(bottom >= 0);
    REQUIRE(top != bottom);

    const auto at = [&](const Vec3& p, Vec2 shift = Vec2::Zero()) {
        return fem::render::pickEdge(drawing, camera, toPixel(camera, p) + shift);
    };
    // The walls are one behind the other: the edge of the one in front.
    CHECK(std::get<SurfaceEdgePick>(checked(at(Vec3(2, 0, 3)))) ==
          SurfaceEdgePick{.surface = front, .edge = top});
    CHECK(std::get<SurfaceEdgePick>(checked(at(Vec3(2, 0, 0), Vec2(0, 4)))) ==
          SurfaceEdgePick{.surface = front, .edge = bottom});
    CHECK_FALSE(at(Vec3(2, 0, 1.5)).has_value());
    // The picker of the plane edge loads takes regions only.
    CHECK_FALSE(
        fem::render::pickRegionEdge(drawing, camera, toPixel(camera, Vec3(2, 0, 3))).has_value());

    // An erased wall leaves the one behind.
    drawing.apply({.removed = {*drawing.find(front)}, .added = {}});
    CHECK(std::get<SurfaceEdgePick>(checked(at(Vec3(2, 0, 3)))).surface == back);
    CHECK(fem::render::surfaceEdgePoints(drawing, {.surface = front, .edge = 0}).empty());
    CHECK(fem::render::surfaceEdgePoints(drawing, {.surface = back, .edge = 99}).empty());
    CHECK(fem::render::surfaceEdgePoints(drawing, {.surface = back, .edge = -1}).empty());
}

TEST_CASE("REQ-035-06: only the solids meshed as surfaces have edges to pick, the poles apart",
          "[shell][region_edge_pick]")
{
    Drawing drawing;
    auto sphere = fem::geom::makeSphere(fem::geom::WorkPlane{}, Vec3::Zero(), 2.0, 1e-6);
    REQUIRE(sphere.has_value());
    const EntityId id = drawing.nextId();
    drawing.apply({.removed = {}, .added = {{.id = id, .shape = *sphere}}});
    const auto pointsOf = [&](int e) {
        return fem::render::surfaceEdgePoints(drawing, {.surface = id, .edge = e});
    };
    CHECK(pointsOf(0).empty()); // a sweep
    const fem::geom::Entity before = *drawing.find(id);
    fem::geom::Entity after = before;
    std::get<fem::geom::SolidEntity>(after.shape).mesh.kind = fem::geom::SolidMeshKind::Surface;
    drawing.apply({.removed = {before}, .added = {after}});
    const auto& shell =
        fem::geom::shellTopology(std::get<fem::geom::SolidEntity>(drawing.find(id)->shape));
    int poles = 0;
    for (std::size_t e = 0; e < shell.edges.size(); ++e) {
        poles += shell.edges[e].degenerate ? 1 : 0;
        CHECK(pointsOf(static_cast<int>(e)).empty() == shell.edges[e].degenerate);
    }
    CHECK(poles == 2);
}

TEST_CASE("REQ-035-06: a region before a surface on the same line", "[shell][region_edge_pick]")
{
    Holed h;
    build(h);
    const auto surface = fem::geom::planeSurface(
        std::get<fem::geom::RegionEntity>(h.drawing.find(h.region)->shape), 1e-6);
    REQUIRE(surface.has_value());
    const EntityId id = h.drawing.nextId();
    h.drawing.apply({.removed = {}, .added = {{.id = id, .shape = *surface}}});
    const Camera camera = topCamera(h.drawing);
    const auto picked =
        fem::render::pickEdge(h.drawing, camera, toPixel(camera, Vec3(5, 0, 0)) + Vec2(0, 3));
    CHECK(std::get<RegionEdgePick>(checked(picked)) ==
          RegionEdgePick{.region = h.region, .loop = 0, .edge = 0});
}
