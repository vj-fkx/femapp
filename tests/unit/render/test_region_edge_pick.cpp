// Feature 024 (design §5.4; REQ-024-10): the region edge nearest to the
// cursor.

#include <fem/geom/drawing.hpp>
#include <fem/render/camera.hpp>
#include <fem/render/region_edge_pick.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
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
