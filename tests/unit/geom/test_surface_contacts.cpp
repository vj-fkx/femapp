// Feature 027, T07 (design §5.7; REQ-027-24, 25): where surfaces cross,
// overlap, or touch a swept solid in part.

#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/surface_contacts.hpp>
#include <fem/geom/ucs.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <utility>
#include <variant>
#include <vector>

using namespace fem::geom;

namespace {

constexpr double kTol = 1e-9;

// A vertical wall over the segment from a to b (z = 0), `height` high.
SurfaceEntity wall(const Vec3& a, const Vec3& b, double height = 2.0)
{
    auto made = extrudeSurface(
        SurfaceProfile{.pieces = {LineEntity{.start = a, .end = b}}, .closed = false},
        Vec3(0, 0, height), kTol);
    REQUIRE(made.has_value());
    return *made;
}

// A horizontal rectangle at the height z.
SurfaceEntity plate(double x0, double y0, double x1, double y1, double z)
{
    RegionEntity region;
    const std::array corners{Vec3(x0, y0, z), Vec3(x1, y0, z), Vec3(x1, y1, z), Vec3(x0, y1, z)};
    RegionLoop loop;
    for (std::size_t k = 0; k < 4; ++k) {
        loop.push_back({.shape = LineEntity{.start = corners[k], .end = corners[(k + 1) % 4]}});
    }
    region.loops.push_back(std::move(loop));
    auto made = planeSurface(region, kTol);
    REQUIRE(made.has_value());
    return *made;
}

struct Scene
{
    Drawing drawing;
    std::vector<EntityId> surfaces;
    std::vector<EntityId> solids;

    EntityId add(EntityShape shape)
    {
        const Entity entity{
            .id = drawing.nextId(), .shape = std::move(shape), .layer = drawing.currentLayer()};
        drawing.apply({.removed = {}, .added = {entity}});
        if (std::holds_alternative<SolidEntity>(entity.shape)) {
            solids.push_back(entity.id);
        } else {
            surfaces.push_back(entity.id);
        }
        return entity.id;
    }
    [[nodiscard]] std::vector<SurfaceContact> contacts() const
    {
        return surfaceContacts(drawing, surfaces, solids, drawing.tolerance());
    }
};

} // namespace

TEST_CASE("REQ-027-22, 25: surfaces joined by an edge are no contact", "[geom][surface_contacts]")
{
    Scene scene;
    scene.add(wall(Vec3(0, 0, 0), Vec3(4, 0, 0)));
    scene.add(wall(Vec3(4, 0, 0), Vec3(4, 3, 0)));
    scene.add(wall(Vec3(10, 0, 0), Vec3(12, 0, 0))); // away
    CHECK(scene.contacts().empty());
}

TEST_CASE("REQ-027-25: surfaces that cross or overlap are told where", "[geom][surface_contacts]")
{
    Scene scene;
    const EntityId a = scene.add(wall(Vec3(0, 0, 0), Vec3(4, 0, 0)));

    SECTION("crossing")
    {
        const EntityId c = scene.add(wall(Vec3(2, -1, 0), Vec3(2, 1, 0)));
        const auto contacts = scene.contacts();
        REQUIRE(contacts.size() == 1);
        CHECK(contacts.front().first == a);
        CHECK(contacts.front().second == c);
        CHECK(contacts.front().kind == SurfaceContact::Kind::Crossing);
        CHECK(std::abs(contacts.front().point.x() - 2.0) < 1e-6);
        CHECK(std::abs(contacts.front().point.y()) < 1e-6);
    }
    SECTION("overlapping")
    {
        scene.add(wall(Vec3(2, 0, 0), Vec3(6, 0, 0)));
        const auto contacts = scene.contacts();
        REQUIRE(contacts.size() == 1);
        CHECK(contacts.front().kind == SurfaceContact::Kind::Overlap);
        CHECK((contacts.front().point - Vec3(3, 0, 1)).norm() < 1e-6);
    }
}

TEST_CASE("REQ-027-24: a surface on part of a swept solid is told", "[geom][surface_contacts]")
{
    Scene scene;
    auto box = makeBox(WorkPlane{}, Vec3::Zero(), Vec3(2, 2, 2), kTol);
    REQUIRE(box.has_value());
    scene.add(*box);

    SECTION("on a whole face, or along an edge: none")
    {
        scene.add(plate(0, 0, 2, 2, 2));
        scene.add(wall(Vec3(2, 0, 0), Vec3(4, 0, 0)));
        CHECK(scene.contacts().empty());
    }
    SECTION("on part of a face")
    {
        scene.add(plate(0.5, 0.5, 1.5, 1.5, 2));
        const auto contacts = scene.contacts();
        REQUIRE(contacts.size() == 1);
        CHECK(contacts.front().kind == SurfaceContact::Kind::PartialSolid);
        CHECK(std::abs(contacts.front().point.z() - 2.0) < 1e-6);
    }
    SECTION("through it")
    {
        scene.add(wall(Vec3(1, -1, 0), Vec3(1, 3, 0)));
        const auto contacts = scene.contacts();
        REQUIRE(contacts.size() == 1);
        CHECK(contacts.front().kind == SurfaceContact::Kind::PartialSolid);
    }
}
