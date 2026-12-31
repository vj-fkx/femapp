// Feature 026: the contacts of the swept items (REQ-026-15, 16).

#include "detail/sweep_check.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/geom/sweep.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <stop_token>
#include <utility>
#include <vector>

namespace {

using fem::geom::CircleEntity;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::PointEntity;
using fem::geom::PolylineEntity;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::SweepKind;
using fem::geom::SweepShape;
using fem::geom::Vec3;
using fem::mesher::SweepConflict;
using fem::mesher::detail::checkSweeps;
using fem::mesher::detail::SurfaceProbe;
using fem::mesher::detail::SweepVolume;
using fem::mesher::detail::touchingSweeps;

constexpr double kTol = 1e-9;
constexpr double kPi = std::numbers::pi;

RegionLoop rectangle(const Vec3& corner, const Vec3& x, const Vec3& y)
{
    const std::vector<Vec3> p{corner, corner + x, corner + x + y, corner + y};
    RegionLoop loop;
    for (std::size_t k = 0; k < 4; ++k) {
        loop.push_back({.shape = LineEntity{.start = p[k], .end = p[(k + 1) % 4]}});
    }
    return loop;
}

RegionLoop circle(const Vec3& center, double radius, const Vec3& normal)
{
    return {{.shape = CircleEntity{.center = center, .radius = radius, .normal = normal}}};
}

SweepVolume extruded(std::vector<RegionLoop> loops, const Vec3& normal, const Vec3& vector)
{
    SweepShape s;
    s.section.normal = normal;
    s.section.loops = std::move(loops);
    s.vector = vector;
    return {s, kTol};
}

SweepVolume box(const Vec3& corner, const Vec3& size)
{
    return extruded({rectangle(corner, Vec3(size.x(), 0, 0), Vec3(0, size.y(), 0))}, Vec3::UnitZ(),
                    Vec3(0, 0, size.z()));
}

SweepVolume sphere(const Vec3& centre, double r)
{
    SweepShape s;
    s.kind = SweepKind::Revolution;
    s.section.normal = Vec3::UnitY();
    s.section.loops = {
        {{.shape = fem::geom::ArcEntity{.center = centre,
                                        .radius = r,
                                        .normal = -Vec3::UnitY(),
                                        .startAngle = -kPi / 2,
                                        .endAngle = kPi / 2}},
         {.shape = LineEntity{.start = centre + Vec3(0, 0, r), .end = centre - Vec3(0, 0, r)}}}};
    s.axisPoint = centre;
    s.angle = 2 * kPi;
    return {s, kTol};
}

const std::vector<EntityId> kIds{EntityId{11}, EntityId{12}, EntityId{13}};

std::vector<SweepConflict> check(const std::vector<SweepVolume>& volumes,
                                 const std::vector<SurfaceProbe>& probes,
                                 const std::vector<Vec3>& inside, int threads = 1)
{
    return checkSweeps(volumes, std::span(kIds).first(volumes.size()), probes, inside, threads);
}

// Entities, and which of them are expected to touch.
struct Scene
{
    Drawing drawing;
    std::vector<EntityId> all;
    std::vector<EntityId> touching;

    void add(fem::geom::EntityShape shape, bool touches)
    {
        const EntityId id = drawing.nextId();
        DrawingEdit edit;
        edit.added.push_back(Entity{.id = id, .shape = std::move(shape)});
        drawing.apply(edit);
        all.push_back(id);
        if (touches) {
            touching.push_back(id);
        }
    }

    void line(const Vec3& a, const Vec3& b, bool touches)
    {
        add(LineEntity{.start = a, .end = b}, touches);
    }

    void region(std::vector<RegionLoop> loops, bool touches)
    {
        RegionEntity region;
        region.loops = std::move(loops);
        add(std::move(region), touches);
    }

    // The square of side w from (x, y, z), flat.
    void square(double x, double y, double z, double w, bool touches)
    {
        region({rectangle(Vec3(x, y, z), Vec3(w, 0, 0), Vec3(0, w, 0))}, touches);
    }
};

} // namespace

TEST_CASE("REQ-026-15: overlaps and partial contacts, each pair once", "[mesher][sweep_check]")
{
    // 0 and 1 overlap; 2 stands on a part of the top of 0.
    const std::vector<SweepVolume> volumes{box(Vec3(0, 0, 0), Vec3(2, 2, 1)),
                                           box(Vec3(1.5, 0, 0), Vec3(2, 2, 1)),
                                           box(Vec3(0, 0, 1), Vec3(1, 1, 1))};
    const std::vector<Vec3> inside{Vec3(0.3, 1.5, 0.5), Vec3(3, 1.5, 0.5), Vec3(0.5, 0.5, 1.5)};
    const std::vector<SurfaceProbe> probes{
        {.point = Vec3(0.5, 0.5, 1), .item = 0}, {.point = Vec3(1.75, 1, 1), .item = 0},
        {.point = Vec3(1.5, 1, 0.5), .item = 1}, {.point = Vec3(2, 1, 0.5), .item = 0},
        {.point = Vec3(0.4, 0.4, 1), .item = 2}, {.point = Vec3(1, 0.5, 1.5), .item = 2}};
    for (const int threads : {1, 4}) {
        const auto found = check(volumes, probes, inside, threads);
        REQUIRE(found.size() == 2);
        CHECK(found[0].kind == SweepConflict::Kind::Overlap);
        CHECK(found[0].first == kIds[0]);
        CHECK(found[0].second == kIds[1]);
        CHECK(found[0].at == Vec3(1.5, 1, 0.5)); // the first overlap, not the contact before it
        CHECK(found[1].kind == SweepConflict::Kind::PartialContact);
        CHECK(found[1].first == kIds[0]);
        CHECK(found[1].second == kIds[2]);
        CHECK(found[1].at == Vec3(0.5, 0.5, 1));
    }
    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source stop;
    stop.request_stop();
    CHECK(checkSweeps(volumes, kIds, probes, inside, 2, stop.get_token()).empty());
}

TEST_CASE("REQ-026-15: many probes, the same with any number of threads", "[mesher][sweep_check]")
{
    const std::vector<SweepVolume> volumes{box(Vec3(0, 0, 0), Vec3(10, 10, 1)),
                                           box(Vec3(5, 5, 1), Vec3(10, 10, 1))};
    std::vector<SurfaceProbe> probes;
    for (int i = 0; i < 100; ++i) {
        for (int j = 0; j < 100; ++j) {
            probes.push_back({.point = Vec3(0.05 + 0.1 * i, 0.05 + 0.1 * j, 1), .item = 0});
        }
    }
    for (const int threads : {1, 3, 8}) {
        const auto found = check(volumes, probes, {Vec3(1, 1, 0.5), Vec3(14, 14, 1.5)}, threads);
        REQUIRE(found.size() == 1);
        CHECK((found[0].at - Vec3(5.05, 5.05, 1)).norm() < 1e-12);
    }
}

TEST_CASE("REQ-026-15: the same solid twice has no probe, but its inside", "[mesher][sweep_check]")
{
    const std::vector<SweepVolume> volumes{box(Vec3(0, 0, 0), Vec3(1, 1, 1)),
                                           box(Vec3(0, 0, 0), Vec3(1, 1, 1))};
    const auto found = check(volumes, {}, {Vec3(0.1, 0.1, 0.1), Vec3(0.1, 0.1, 0.1)});
    REQUIRE(found.size() == 1);
    CHECK(found[0].kind == SweepConflict::Kind::Overlap);
}

TEST_CASE("REQ-026-15: a contact along a line or at a point is allowed", "[mesher][sweep_check]")
{
    // Under a cylinder that lies along x, and over a sphere, the middle of the
    // face of the box may be the middle of an element face too.
    const SweepVolume cube = box(Vec3(0, 0, 0), Vec3(1, 1, 1));
    const SweepVolume lying =
        extruded({circle(Vec3(0, 0.5, 1.5), 0.5, Vec3::UnitX())}, Vec3::UnitX(), Vec3(1, 0, 0));
    CHECK(check({cube, lying, sphere(Vec3(0.5, 0.5, -0.5), 0.5)},
                {{.point = Vec3(0.5, 0.5, 1), .item = 0},
                 {.point = Vec3(0.5, 0.5, 1), .item = 1},
                 {.point = Vec3(0.5, 0.5, 0), .item = 0}},
                {Vec3(0.3, 0.3, 0.3), Vec3(0.5, 0.5, 1.5), Vec3(0.5, 0.5, -0.5)})
              .empty());
    // Two boxes with only an edge in common.
    CHECK(check({cube, box(Vec3(1, 1, 0), Vec3(1, 1, 1))}, {{.point = Vec3(1, 1, 0.5), .item = 0}},
                {Vec3(0.3, 0.3, 0.3), Vec3(1.5, 1.5, 0.5)})
              .empty());
}

TEST_CASE("REQ-026-15: a pin longer than its hole touches it in part", "[mesher][sweep_check]")
{
    const SweepVolume plate = extruded({rectangle(Vec3(-1, -1, 0), Vec3(2, 0, 0), Vec3(0, 2, 0)),
                                        circle(Vec3::Zero(), 0.5, -Vec3::UnitZ())},
                                       Vec3::UnitZ(), Vec3(0, 0, 1));
    const SweepVolume pin =
        extruded({circle(Vec3::Zero(), 0.5, Vec3::UnitZ())}, Vec3::UnitZ(), Vec3(0, 0, 3));
    const auto found = check({plate, pin}, {{.point = Vec3(0, 0.5, 0.75), .item = 1}},
                             {Vec3(0.8, 0.8, 0.5), Vec3(0, 0, 2)});
    REQUIRE(found.size() == 1);
    CHECK(found[0].kind == SweepConflict::Kind::PartialContact);
    CHECK(found[0].at == Vec3(0, 0.5, 0.75));
}

TEST_CASE("REQ-026-16: the points and bars that touch a solid", "[mesher][sweep_check]")
{
    const std::vector<SweepVolume> volumes{box(Vec3(0, 0, 0), Vec3(1, 1, 1)),
                                           sphere(Vec3(5, 0, 0), 1)};
    Scene s;
    s.add(PointEntity{.position = Vec3(1, 0.5, 0.5)}, true);
    s.add(PointEntity{.position = Vec3(1.01, 0.5, 0.5)}, false);
    s.line(Vec3(1, 1, 1), Vec3(2, 2, 2), true);            // from a corner
    s.line(Vec3(1.001, 1, 1), Vec3(2, 2, 2), false);       // beside it
    s.line(Vec3(-3, 0.3, 0.4), Vec3(3, 0.35, 0.45), true); // through
    s.line(Vec3(-300, 0, 1), Vec3(3.4, 0, 1), true);       // along an edge
    s.line(Vec3(-3, 0, 1.0001), Vec3(3, 0, 1.0001), false);
    s.line(Vec3(1, 1.5, 0.5), Vec3(1.6, 1, 0.5), false);    // past the edge
    s.line(Vec3(0.5, 1.5, 0.5), Vec3(1.5, 0.5, 0.5), true); // at the edge only
    s.line(Vec3(3.3, 0.6, 0.8), Vec3(9.1, 0.6, 0.8), true); // tangent to the sphere
    s.line(Vec3(3.3, 0.6003, 0.8004), Vec3(9.1, 0.6003, 0.8004), false);
    s.add(CircleEntity{.center = Vec3(5, 0, 0), .radius = 1.5}, false); // around it
    s.add(CircleEntity{.center = Vec3(5, 2, 0), .radius = 1.0}, true);  // tangent, outside
    s.add(PolylineEntity{.vertices = {Vec3(0.5, 0.5, 3), Vec3(0.5, 0.5, 1.5), Vec3(0.2, 0.2, 0.9),
                                      Vec3(3, 3, 3)}},
          true);
    CHECK(touchingSweeps(s.drawing, s.all, volumes, kTol) == s.touching);
    CHECK(touchingSweeps(s.drawing, s.all, {}, kTol).empty());
}

TEST_CASE("REQ-026-16: the regions that touch a solid", "[mesher][sweep_check]")
{
    const std::vector<SweepVolume> volumes{box(Vec3(0, 0, 0), Vec3(1, 1, 1)),
                                           sphere(Vec3(5, 0.013, 0), 1)};
    Scene s;
    s.square(0.2, 0.2, 1, 0.3, true);  // on the top
    s.square(-1, -1, 1, 3, true);      // the top inside it
    s.square(-1, -1, 0.5, 3, true);    // cut by the box, its border free
    s.square(-1, -1, 1.001, 3, false); // just over
    s.square(1, 1, 1, 2.5, true);      // a corner
    s.square(3.4, -1.7, 1, 3, true);   // tangent to the sphere
    s.square(3.4, -1.7, 1.0001, 3, false);
    // The box goes through the hole, clear of it or by its edges.
    const RegionLoop outer = rectangle(Vec3(-2, -2, 0.5), Vec3(5, 0, 0), Vec3(0, 5, 0));
    const Vec3 centre(0.5, 0.5, 0.5);
    s.region({outer, circle(centre, 0.75, -Vec3::UnitZ())}, false);
    s.region({outer, circle(centre, std::sqrt(0.5) - 1e-5, -Vec3::UnitZ())}, true);
    CHECK(touchingSweeps(s.drawing, s.all, volumes, kTol) == s.touching);
}
