#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/measure.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/ucs.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <variant>
#include <vector>

// Feature 019, T12 to T16 (design §4.2, §5.4 to §5.6; REQ-019-12 to 15,
// 19 to 21, 25, 28): the regions in geom.

namespace {

// The value of an optional a test has just required: clang-tidy's
// bugprone-unchecked-optional-access does not see through Catch2's REQUIRE.
template <typename T>
const T& checked(const std::optional<T>& value)
{
    if (!value.has_value()) {
        throw std::logic_error("the optional is empty");
    }
    return *value;
}

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::EllipseEntity;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::RegionEdge;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::SplineEntity;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;

bool near(const Vec3& a, const Vec3& b, double tol = 1e-9)
{
    return (a - b).norm() <= tol * std::max(1.0, b.norm());
}

// Twice the area of the points of a loop about `normal`.
double loopArea(const RegionLoop& loop, const Vec3& normal)
{
    const std::vector<Vec3> points = fem::geom::loopPoints(loop);
    Vec3 sum = Vec3::Zero();
    for (std::size_t i = 0; i < points.size(); ++i) {
        sum += points[i].cross(points[(i + 1) % points.size()]);
    }
    return sum.dot(normal) / 2.0;
}

// Each edge ends where the next starts.
bool closedLoop(const RegionLoop& loop)
{
    for (std::size_t i = 0; i < loop.size(); ++i) {
        if (!near(fem::geom::edgeEnd(loop[i]), fem::geom::edgeStart(loop[(i + 1) % loop.size()]),
                  1e-9)) {
            return false;
        }
    }
    return true;
}

// The outer loop counterclockwise about the normal, the holes clockwise.
bool oriented(const RegionEntity& region)
{
    for (std::size_t i = 0; i < region.loops.size(); ++i) {
        const double area = loopArea(region.loops[i], region.normal);
        if (!closedLoop(region.loops[i]) || (i == 0) != (area > 0.0)) {
            return false;
        }
    }
    return true;
}

// A 4 x 2 rectangle topped by a half circle of radius 2, with a hole: a
// circle of radius 0.5. Area 8 + 2 pi - pi / 4.
RegionEntity arched()
{
    RegionEntity region;
    region.loops.push_back(
        {{.shape = LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)}},
         {.shape = LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(4, 2, 0)}},
         {.shape =
              ArcEntity{
                  .center = Vec3(2, 2, 0), .radius = 2.0, .startAngle = 0.0, .endAngle = kPi}},
         {.shape = LineEntity{.start = Vec3(0, 2, 0), .end = Vec3(0, 0, 0)}}});
    region.loops.push_back(
        {{.shape = CircleEntity{.center = Vec3(2, 1.5, 0), .radius = 0.5}, .reversed = true}});
    return region;
}

// A quadratic spline from (0, 0, 0) to (2, 0, 0) through the control
// point (1, -1, 0), closed by a line: every kind of edge but the ellipse.
SplineEntity bowl()
{
    return SplineEntity{.degree = 2,
                        .controlPoints = {Vec3(0, 0, 0), Vec3(1, -1, 0), Vec3(2, 0, 0)},
                        .knots = {0, 0, 0, 1, 1, 1},
                        .weights = {1, 1, 1},
                        .fitPoints = {},
                        .closed = false};
}

Entity entityOf(const RegionEntity& region, std::uint64_t id = 1)
{
    return Entity{.id = EntityId{id}, .shape = region};
}

} // namespace

// --- T12: the entity -------------------------------------------------------

TEST_CASE("a region is an entity with loops", "[geom][region]")
{
    const RegionEntity region = arched();
    CHECK(oriented(region));
    const Entity entity = entityOf(region);
    CHECK(fem::geom::isRegion(entity));
    CHECK_FALSE(fem::geom::isDimension(entity));

    // The bounds by the edges: the top of the half circle at y = 4.
    Drawing drawing;
    drawing.apply(DrawingEdit{.removed = {}, .added = {entityOf(region, 7)}});
    const auto box = drawing.bounds();
    REQUIRE(box.has_value());
    CHECK(near(checked(box).min, Vec3(0, 0, 0), 1e-6));
    CHECK(near(checked(box).max, Vec3(4, 4, 0), 1e-6));

    // Drawn and picked by the segments of the edges, with its id.
    const auto segments = fem::geom::segmentsOf(entity, 0.01);
    REQUIRE(segments.size() > 5);
    CHECK(std::ranges::all_of(segments, [](const auto& s) { return s.entity == EntityId{1}; }));
}

TEST_CASE("the curves and the exploded region, edge by edge", "[geom][region]")
{
    RegionEntity region;
    region.loops.push_back(
        {{.shape = bowl()}, {.shape = LineEntity{.start = Vec3(2, 0, 0), .end = Vec3(0, 0, 0)}}});
    region.loops.push_back(
        {{.shape =
              EllipseEntity{.center = Vec3(1, -0.4, 0), .majorAxis = Vec3(0.3, 0, 0), .ratio = 0.5},
          .reversed = true}});
    region.loops.push_back(
        {{.shape =
              ArcEntity{
                  .center = Vec3(5, 0, 0), .radius = 1.0, .startAngle = 0.0, .endAngle = kPi}},
         {.shape = LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(6, 0, 0)}}});
    region.loops.push_back({{.shape = CircleEntity{.center = Vec3(9, 0, 0), .radius = 1.0}}});

    const auto curves = fem::geom::regionCurves(region);
    REQUIRE(curves.size() == 6);
    using fem::geom::CurveKind;
    CHECK(curves[0]->kind() == CurveKind::Spline);
    CHECK(curves[1]->kind() == CurveKind::Line);
    CHECK(curves[2]->kind() == CurveKind::Ellipse);
    CHECK(curves[3]->kind() == CurveKind::Arc);
    CHECK(curves[4]->kind() == CurveKind::Line);
    CHECK(curves[5]->kind() == CurveKind::Arc);

    const auto shapes = fem::geom::explodedRegion(region);
    REQUIRE(shapes.size() == 6);
    CHECK(std::holds_alternative<SplineEntity>(shapes[0]));
    CHECK(std::holds_alternative<LineEntity>(shapes[1]));
    CHECK(std::holds_alternative<EllipseEntity>(shapes[2]));
    CHECK(std::holds_alternative<ArcEntity>(shapes[3]));
    CHECK(std::holds_alternative<LineEntity>(shapes[4]));
    CHECK(std::holds_alternative<CircleEntity>(shapes[5])); // a circle stays a circle
    CHECK(std::get<SplineEntity>(shapes[0]).controlPoints == bowl().controlPoints);

    // The walk of a reversed edge starts at the end of its curve.
    CHECK(near(fem::geom::edgeStart(region.loops[0][1]), Vec3(2, 0, 0)));
    const RegionEdge back{.shape = LineEntity{.start = Vec3(2, 0, 0), .end = Vec3(0, 0, 0)},
                          .reversed = true};
    CHECK(near(fem::geom::edgeStart(back), Vec3(0, 0, 0)));
    CHECK(near(fem::geom::edgeEnd(back), Vec3(2, 0, 0)));
}

TEST_CASE("a region moved, turned and mirrored keeps its loops oriented", "[geom][region]")
{
    const Entity entity = entityOf(arched());
    const double area = loopArea(arched().loops[0], Vec3::UnitZ());

    const Entity moved = fem::geom::translated(entity, Vec3(10, -3, 2), EntityId{2});
    const auto& m = std::get<RegionEntity>(moved.shape);
    CHECK(oriented(m));
    CHECK(near(fem::geom::edgeStart(m.loops[0][0]), Vec3(10, -3, 2)));
    CHECK(std::get<CircleEntity>(m.loops[1][0].shape).center == Vec3(12, -1.5, 2));

    const Entity turned = fem::geom::transformed(
        entity, fem::geom::Similarity::rotationZ(Vec3(1, 1, 0), kPi / 3.0), EntityId{3});
    const auto& t = std::get<RegionEntity>(turned.shape);
    CHECK(oriented(t));
    CHECK(near(t.normal, Vec3::UnitZ()));
    CHECK(std::abs(loopArea(t.loops[0], t.normal) - area) < 1e-3 * area); // the chords differ

    const auto mirror = fem::geom::Similarity::mirror(Vec3(0, 0, 0), Vec3(1, 1, 0), 1e-9);
    REQUIRE(mirror.has_value());
    const Entity mirrored = fem::geom::transformed(entity, checked(mirror), EntityId{4});
    const auto& r = std::get<RegionEntity>(mirrored.shape);
    CHECK(oriented(r));
    CHECK(near(r.normal, Vec3::UnitZ()));
    CHECK(std::abs(loopArea(r.loops[0], r.normal) - area) < 1e-3 * area); // the chords differ
    // Mirrored in y = x: the half circle now bulges toward +x, to x = 4.
    Drawing drawing;
    drawing.apply(DrawingEdit{.removed = {}, .added = {mirrored}});
    const auto box = drawing.bounds();
    REQUIRE(box.has_value());
    CHECK(near(checked(box).max, Vec3(4, 4, 0), 1e-6));
    CHECK(std::ranges::any_of(r.loops[0], [](const RegionEdge& e) {
        const auto* arc = std::get_if<ArcEntity>(&e.shape);
        return arc != nullptr && near(arc->center, Vec3(2, 2, 0));
    }));
}

TEST_CASE("the geometry revision moves with a region", "[geom][region]")
{
    Drawing drawing;
    const auto g0 = drawing.geometryRevision();
    drawing.apply(DrawingEdit{.removed = {}, .added = {entityOf(arched(), 1)}});
    CHECK(drawing.geometryRevision() != g0);
}

TEST_CASE("the edges and UCS Object leave a region to its plane", "[geom][region]")
{
    // The EdgeSet of TRIM and EXTEND has no curve for a region.
    const fem::geom::EdgeSet edges(std::vector<Entity>{entityOf(arched())});
    CHECK(edges.size() == 0);

    // UCS Object: the normal, the origin at the start of the first edge, X
    // along it.
    RegionEntity region = arched();
    const auto ucs = fem::geom::ucsFromObject(fem::geom::Ucs{}, entityOf(region), 1e-9);
    REQUIRE(ucs.has_value());
    CHECK(near(checked(ucs).origin, Vec3(0, 0, 0)));
    CHECK(near(checked(ucs).x, Vec3::UnitX()));
    CHECK(near(checked(ucs).z(), Vec3::UnitZ()));
    fem::geom::reverseLoop(region.loops[0]);
    region.normal = -Vec3::UnitZ();
    const auto back = fem::geom::ucsFromObject(fem::geom::Ucs{}, entityOf(region), 1e-9);
    REQUIRE(back.has_value());
    CHECK(near(checked(back).origin, Vec3(0, 0, 0)));
    CHECK(near(checked(back).x, Vec3::UnitY()));
    CHECK(near(checked(back).z(), -Vec3::UnitZ()));
}

// --- T13: the area and the properties --------------------------------------

namespace {

using fem::geom::AreaProperties;
using fem::geom::WorkPlane;

// The rectangle [x0, x1] x [y0, y1] at height z, counterclockwise about +Z.
RegionLoop rectangle(double x0, double y0, double x1, double y1, double z = 0.0)
{
    const Vec3 a(x0, y0, z);
    const Vec3 b(x1, y0, z);
    const Vec3 c(x1, y1, z);
    const Vec3 d(x0, y1, z);
    return {{.shape = LineEntity{.start = a, .end = b}},
            {.shape = LineEntity{.start = b, .end = c}},
            {.shape = LineEntity{.start = c, .end = d}},
            {.shape = LineEntity{.start = d, .end = a}}};
}

RegionLoop hole(RegionLoop loop)
{
    fem::geom::reverseLoop(loop);
    return loop;
}

RegionLoop circle(const Vec3& center, double radius)
{
    return {{.shape = CircleEntity{.center = center, .radius = radius}}};
}

AreaProperties propertiesOf(std::vector<RegionEntity> regions, const WorkPlane& frame = {})
{
    const auto p = fem::geom::areaProperties(regions, frame, 1e-9);
    REQUIRE(p.has_value());
    return checked(p);
}

bool same(double a, double b)
{
    return std::abs(a - b) <= 1e-9 * std::max(1.0, std::abs(b));
}

} // namespace

TEST_CASE("the properties of a rectangle", "[geom][region][area]")
{
    const AreaProperties p = propertiesOf({RegionEntity{.loops = {rectangle(1, 2, 4, 4)}}});
    CHECK(same(p.area, 6.0));
    CHECK(same(p.perimeter, 10.0));
    CHECK(same(p.centroid.x(), 2.5));
    CHECK(same(p.centroid.y(), 3.0));
    CHECK(same(p.icx, 2.0)); // b h^3 / 12
    CHECK(same(p.icy, 4.5)); // h b^3 / 12
    CHECK(std::abs(p.icxy) < 1e-9);
    CHECK(same(p.ixx, 56.0));
    CHECK(same(p.iyy, 42.0));
    CHECK(same(p.ixy, 45.0));
    CHECK(same(p.radiusX, std::sqrt(2.0 / 6.0)));
    CHECK(same(p.radiusY, std::sqrt(4.5 / 6.0)));
    CHECK(same(p.i1, 4.5));
    CHECK(same(p.i2, 2.0));
    CHECK(same(std::abs(p.axis1.y()), 1.0)); // 4.5 is about the vertical axis
    CHECK(same(p.box.min.x(), 1.0));
    CHECK(same(p.box.min.y(), 2.0));
    CHECK(same(p.box.max.x(), 4.0));
    CHECK(same(p.box.max.y(), 4.0));
}

TEST_CASE("the properties of a circle and of a ring", "[geom][region][area]")
{
    const AreaProperties disk = propertiesOf({RegionEntity{.loops = {circle(Vec3(1, 1, 0), 2.0)}}});
    CHECK(same(disk.area, 4.0 * kPi));
    CHECK(same(disk.perimeter, 4.0 * kPi));
    CHECK(same(disk.centroid.x(), 1.0));
    CHECK(same(disk.centroid.y(), 1.0));
    CHECK(same(disk.icx, 4.0 * kPi)); // pi r^4 / 4
    CHECK(same(disk.icy, 4.0 * kPi));
    CHECK(std::abs(disk.icxy) < 1e-9);
    CHECK(same(disk.box.min.x(), -1.0));
    CHECK(same(disk.box.max.y(), 3.0));

    RegionEntity ring{.loops = {circle(Vec3::Zero(), 2.0), circle(Vec3::Zero(), 1.0)}};
    fem::geom::orientLoops(ring);
    CHECK(ring.loops[1][0].reversed);
    const AreaProperties r = propertiesOf({ring});
    CHECK(same(r.area, 3.0 * kPi));
    CHECK(same(r.perimeter, 6.0 * kPi));
    CHECK(same(r.icx, 15.0 * kPi / 4.0));
    CHECK(std::abs(r.centroid.norm()) < 1e-9);
}

TEST_CASE("the properties of an L, of a square with a hole and of a sector", "[geom][region][area]")
{
    const Vec3 o = Vec3::Zero();
    const RegionEntity l{
        .loops = {{{.shape = LineEntity{.start = o, .end = Vec3(4, 0, 0)}},
                   {.shape = LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(4, 1, 0)}},
                   {.shape = LineEntity{.start = Vec3(4, 1, 0), .end = Vec3(1, 1, 0)}},
                   {.shape = LineEntity{.start = Vec3(1, 1, 0), .end = Vec3(1, 3, 0)}},
                   {.shape = LineEntity{.start = Vec3(1, 3, 0), .end = Vec3(0, 3, 0)}},
                   {.shape = LineEntity{.start = Vec3(0, 3, 0), .end = o}}}}};
    const AreaProperties p = propertiesOf({l});
    CHECK(same(p.area, 6.0));
    CHECK(same(p.centroid.x(), 1.5));
    CHECK(same(p.centroid.y(), 1.0));
    CHECK(same(p.ixx, 10.0));
    CHECK(same(p.iyy, 22.0));
    CHECK(same(p.ixy, 6.0));
    CHECK(same(p.icxy, -3.0));
    // The principal moments: the eigenvalues of [[Icx, -Icxy], [-Icxy, Icy]].
    const double icx = 10.0 - 6.0;
    const double icy = 22.0 - 6.0 * 2.25;
    const double mean = (icx + icy) / 2.0;
    const double radius = std::hypot((icx - icy) / 2.0, 3.0);
    CHECK(same(p.i1, mean + radius));
    CHECK(same(p.i2, mean - radius));
    CHECK(same(p.i1 + p.i2, p.icx + p.icy));

    const AreaProperties holed =
        propertiesOf({RegionEntity{.loops = {rectangle(0, 0, 4, 4), hole(rectangle(1, 1, 2, 2))}}});
    CHECK(same(holed.area, 15.0));
    CHECK(same(holed.perimeter, 20.0));
    CHECK(same(holed.centroid.x(), (16.0 * 2.0 - 1.5) / 15.0));
    CHECK(same(holed.ixx, 256.0 / 3.0 - 7.0 / 3.0));

    // A quarter of a disk of radius 2.
    const RegionEntity sector{
        .loops = {
            {{.shape = LineEntity{.start = o, .end = Vec3(2, 0, 0)}},
             {.shape =
                  ArcEntity{.center = o, .radius = 2.0, .startAngle = 0.0, .endAngle = kPi / 2.0}},
             {.shape = LineEntity{.start = Vec3(0, 2, 0), .end = o}}}}};
    const AreaProperties q = propertiesOf({sector});
    CHECK(same(q.area, kPi));
    CHECK(same(q.centroid.x(), 8.0 / (3.0 * kPi)));
    CHECK(same(q.ixx, kPi)); // pi r^4 / 16
    CHECK(same(q.ixy, 2.0)); // r^4 / 8
    CHECK(same(q.perimeter, 4.0 + kPi));
}

TEST_CASE("the properties of a half ellipse", "[geom][region][area]")
{
    // The upper half of the ellipse of semi-axes 3 and 1, closed by its axis.
    const RegionEntity half{
        .loops = {{{.shape = EllipseEntity{.center = Vec3::Zero(),
                                           .majorAxis = Vec3(3, 0, 0),
                                           .ratio = 1.0 / 3.0,
                                           .startParameter = 0.0,
                                           .endParameter = kPi}},
                   {.shape = LineEntity{.start = Vec3(-3, 0, 0), .end = Vec3(3, 0, 0)}}}}};
    const AreaProperties p = propertiesOf({half});
    CHECK(same(p.area, 1.5 * kPi));
    CHECK(same(p.centroid.y(), 4.0 / (3.0 * kPi)));
    CHECK(std::abs(p.centroid.x()) < 1e-9);
    CHECK(same(p.ixx, 3.0 * kPi / 8.0));  // pi a b^3 / 8
    CHECK(same(p.iyy, 27.0 * kPi / 8.0)); // pi a^3 b / 8
}

TEST_CASE("coplanar regions add up; others are refused", "[geom][region][area]")
{
    const RegionEntity square{.loops = {rectangle(0, 0, 2, 2)}};
    const RegionEntity disk{.loops = {circle(Vec3(5, 0, 0), 1.0)}};
    const AreaProperties both = propertiesOf({square, disk});
    CHECK(same(both.area, 4.0 + kPi));
    CHECK(same(both.centroid.x(), (4.0 * 1.0 + kPi * 5.0) / (4.0 + kPi)));
    CHECK(same(both.box.max.x(), 6.0));

    // A region facing -Z, its outer loop clockwise about +Z: the same area.
    const RegionEntity down{.normal = -Vec3::UnitZ(), .loops = {hole(rectangle(0, 0, 2, 2))}};
    CHECK(same(propertiesOf({down}).area, 4.0));

    const RegionEntity raised{.loops = {rectangle(0, 0, 2, 2, 1.0)}};
    const std::vector<RegionEntity> apart{square, raised};
    CHECK_FALSE(fem::geom::areaProperties(apart, WorkPlane{}, 1e-9).has_value());
    const RegionEntity side{.normal = Vec3::UnitX(), .loops = {}};
    const std::vector<RegionEntity> tilted{square, side};
    CHECK_FALSE(fem::geom::areaProperties(tilted, WorkPlane{}, 1e-9).has_value());

    // In its own plane, at height 1: the frame of MASSPROP.
    const WorkPlane frame = fem::geom::massPropFrame(raised, fem::geom::Ucs{}, 1e-9);
    CHECK(near(frame.origin, Vec3(0, 0, 1)));
    CHECK(near(frame.axes.z, Vec3::UnitZ()));
    CHECK(same(propertiesOf({raised}, frame).area, 4.0));
    const WorkPlane world = fem::geom::massPropFrame(square, fem::geom::Ucs{}, 1e-9);
    CHECK(near(world.origin, Vec3::Zero()));
    CHECK(near(world.axes.x, Vec3::UnitX()));
}

// --- T14, T15: buildRegions ------------------------------------------------

namespace {

using fem::geom::PolylineEntity;
using fem::geom::RegionBuild;

// A drawing of the shapes, with ids 1, 2, ... in order.
struct Sketch
{
    Drawing drawing;
    std::vector<EntityId> ids;

    explicit Sketch(std::vector<fem::geom::EntityShape> shapes)
    {
        DrawingEdit edit;
        for (auto& shape : shapes) {
            const EntityId id = drawing.nextId();
            ids.push_back(id);
            edit.added.push_back({.id = id, .shape = std::move(shape)});
        }
        drawing.apply(edit);
    }

    [[nodiscard]] RegionBuild build() const { return fem::geom::buildRegions(drawing, ids); }
};

LineEntity segment(const Vec3& a, const Vec3& b)
{
    return LineEntity{.start = a, .end = b};
}

double regionArea(const RegionEntity& region)
{
    return propertiesOf({region}).area;
}

} // namespace

TEST_CASE("REGION of a circle and of a closed polyline with arcs", "[geom][region][build]")
{
    const Sketch circle({CircleEntity{.center = Vec3(1, 1, 0), .radius = 2.0}});
    const RegionBuild one = circle.build();
    REQUIRE(one.regions.size() == 1);
    CHECK(one.loops == 1);
    CHECK(one.used == circle.ids);
    CHECK(oriented(one.regions[0]));
    CHECK(same(regionArea(one.regions[0]), 4.0 * kPi));

    // A square whose top is a half circle bulging out, and a negative bulge
    // that bites into the right side: the same area as the AREA of the 018.
    const PolylineEntity polyline{
        .vertices = {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 2, 0), Vec3(0, 2, 0)},
        .closed = true,
        .bulges = {0.0, -0.3, 1.0, 0.0}};
    const Sketch drawn({polyline});
    const RegionBuild built = drawn.build();
    REQUIRE(built.regions.size() == 1);
    const RegionEntity& region = built.regions[0];
    CHECK(oriented(region));
    REQUIRE(region.loops[0].size() == 4);
    CHECK(std::holds_alternative<ArcEntity>(region.loops[0][1].shape));
    CHECK(std::holds_alternative<ArcEntity>(region.loops[0][2].shape));
    const auto expected = fem::geom::areaOf(Entity{.id = EntityId{1}, .shape = polyline});
    REQUIRE(expected.has_value());
    CHECK(same(regionArea(region), expected->area));
    CHECK(same(propertiesOf({region}).perimeter, expected->perimeter));
}

TEST_CASE("REGION joins lines and arcs drawn any way", "[geom][region][build]")
{
    // A rectangle topped by a half circle: one side drawn backwards, and an
    // end left a third of the tolerance away.
    // The tolerance of the drawing is 1e-9 of its diagonal, about 5.7e-9.
    const double tol = 4.5e-9;
    const Sketch sketch(
        {segment(Vec3(0, 0, 0), Vec3(4, 0, 0)), segment(Vec3(4, 2, 0), Vec3(4, 0, 0)),
         ArcEntity{.center = Vec3(2, 2, 0), .radius = 2.0, .startAngle = 0.0, .endAngle = kPi},
         segment(Vec3(0, 0, 0), Vec3(0, 2.0 + tol / 3.0, 0))});
    const RegionBuild built = sketch.build();
    REQUIRE(built.regions.size() == 1);
    CHECK(built.used.size() == 4);
    CHECK(built.loops == 1);
    const RegionEntity& region = built.regions[0];
    CHECK(region.loops[0].size() == 4);
    CHECK(oriented(region));
    CHECK(near(region.normal, Vec3::UnitZ()));
    CHECK(std::abs(regionArea(region) - (8.0 + 2.0 * kPi)) < 1e-8);
    // The sources are left as they were.
    CHECK(std::get<LineEntity>(sketch.drawing.find(sketch.ids[3])->shape).end.y() > 2.0);
}

TEST_CASE("REGION counts the open and the branched chains", "[geom][region][build]")
{
    const Vec3 a(0, 0, 0);
    const Vec3 b(2, 0, 0);
    const Vec3 c(2, 2, 0);
    const Vec3 d(0, 2, 0);
    const Sketch open({segment(a, b), segment(b, c), segment(c, d)});
    const RegionBuild o = open.build();
    CHECK(o.regions.empty());
    CHECK(o.open == 3);
    CHECK(o.used.empty());

    // Two triangles on a shared side: three sides meet at b and at d.
    const Sketch theta({segment(a, b), segment(b, d), segment(d, a), segment(b, c), segment(c, d)});
    const RegionBuild t = theta.build();
    CHECK(t.regions.empty());
    CHECK(t.branched == 5);

    // A loop beside them is still made.
    const Sketch both({segment(a, b), segment(b, c), segment(c, d),
                       CircleEntity{.center = Vec3(10, 0, 0), .radius = 1.0}});
    const RegionBuild m = both.build();
    CHECK(m.regions.size() == 1);
    CHECK(m.open == 3);
}

TEST_CASE("REGION nests the holes and the islands", "[geom][region][build]")
{
    const auto square = [](double x0, double y0, double x1, double y1) {
        return PolylineEntity{
            .vertices = {Vec3(x0, y0, 0), Vec3(x1, y0, 0), Vec3(x1, y1, 0), Vec3(x0, y1, 0)},
            .closed = true};
    };
    const Sketch holes({square(0, 0, 10, 4), CircleEntity{.center = Vec3(2, 2, 0), .radius = 1.0},
                        CircleEntity{.center = Vec3(7, 2, 0), .radius = 1.5}});
    const RegionBuild h = holes.build();
    REQUIRE(h.regions.size() == 1);
    CHECK(h.loops == 3);
    CHECK(h.regions[0].loops.size() == 3);
    CHECK(oriented(h.regions[0]));
    CHECK(same(regionArea(h.regions[0]), 40.0 - kPi - 2.25 * kPi));

    // An island in a hole: two regions.
    const Sketch island({CircleEntity{.center = Vec3(5, 5, 0), .radius = 1.0}, square(0, 0, 10, 10),
                         square(2, 2, 8, 8)});
    const RegionBuild i = island.build();
    REQUIRE(i.regions.size() == 2);
    const double a0 = regionArea(i.regions[0]);
    const double a1 = regionArea(i.regions[1]);
    CHECK(same(std::max(a0, a1), 100.0 - 36.0));
    CHECK(same(std::min(a0, a1), kPi));
    CHECK(i.used.size() == 3);

    // Loops in different planes do not nest.
    const Sketch stacked({CircleEntity{.center = Vec3(0, 0, 0), .radius = 2.0},
                          CircleEntity{.center = Vec3(0, 0, 1), .radius = 1.0}});
    const RegionBuild s = stacked.build();
    REQUIRE(s.regions.size() == 2);
    CHECK(s.regions[0].loops.size() == 1);
    CHECK(s.regions[1].loops.size() == 1);
}

TEST_CASE("REGION leaves out the loops not plane or crossing", "[geom][region][build]")
{
    const Sketch bent({segment(Vec3(0, 0, 0), Vec3(2, 0, 0)), segment(Vec3(2, 0, 0), Vec3(2, 2, 1)),
                       segment(Vec3(2, 2, 1), Vec3(0, 2, 0)),
                       segment(Vec3(0, 2, 0), Vec3(0, 0, 0))});
    const RegionBuild b = bent.build();
    CHECK(b.regions.empty());
    CHECK(b.notPlanar == 4);

    // A bow: its first and third sides cross.
    const Sketch bow({segment(Vec3(0, 0, 0), Vec3(3, 3, 0)), segment(Vec3(3, 3, 0), Vec3(3, 0, 0)),
                      segment(Vec3(3, 0, 0), Vec3(0, 1, 0)),
                      segment(Vec3(0, 1, 0), Vec3(0, 0, 0))});
    const RegionBuild w = bow.build();
    CHECK(w.regions.empty());
    CHECK(w.selfCrossing == 4);

    // Two circles that cross; a third one apart is made.
    const Sketch rings({CircleEntity{.center = Vec3(0, 0, 0), .radius = 1.0},
                        CircleEntity{.center = Vec3(1, 0, 0), .radius = 1.0},
                        CircleEntity{.center = Vec3(5, 0, 0), .radius = 1.0}});
    const RegionBuild r = rings.build();
    CHECK(r.regions.size() == 1);
    CHECK(r.crossing == 2);
    CHECK(r.used == std::vector<EntityId>{rings.ids[2]});
}

// --- T16: the triangles ----------------------------------------------------

namespace {

double trianglesArea(const std::vector<std::array<Vec3, 3>>& triangles, const Vec3& normal)
{
    double sum = 0.0;
    for (const auto& [a, b, c] : triangles) {
        sum += (b - a).cross(c - a).dot(normal) / 2.0;
    }
    return sum;
}

// Every triangle faces `normal`.
bool faces(const std::vector<std::array<Vec3, 3>>& triangles, const Vec3& normal)
{
    return std::ranges::all_of(triangles, [&](const auto& t) {
        const Vec3 n = (t[1] - t[0]).cross(t[2] - t[0]);
        return n.norm() > 0.0 && near(n.normalized(), normal, 1e-6);
    });
}

} // namespace

TEST_CASE("the triangles of a region cover its area", "[geom][region][triangles]")
{
    constexpr double kSag = 1e-3;
    // A rectangle with a square hole and a round one.
    const RegionEntity holed{.loops = {rectangle(0, 0, 10, 4), hole(rectangle(1, 1, 3, 3)),
                                       hole(circle(Vec3(7, 2, 0), 1.0))}};
    const auto t = fem::geom::regionTriangles(holed, kSag);
    CHECK(faces(t, Vec3::UnitZ()));
    const double area = regionArea(holed);
    // Chords within a sag s lose about 2/3 s of area a unit of perimeter.
    const double perimeter = propertiesOf({holed}).perimeter;
    CHECK(std::abs(trianglesArea(t, Vec3::UnitZ()) - area) < kSag * perimeter);
    for (const auto& [a, b, c] : t) {
        const Vec3 g = (a + b + c) / 3.0;
        CHECK_FALSE((g.x() > 1.0 && g.x() < 3.0 && g.y() > 1.0 && g.y() < 3.0));
        CHECK((g - Vec3(7, 2, 0)).norm() > 1.0 - kSag);
    }

    // A circle.
    const RegionEntity disk{.loops = {circle(Vec3(1, 2, 3), 2.0)}};
    const auto d = fem::geom::regionTriangles(disk, kSag);
    CHECK(faces(d, Vec3::UnitZ()));
    CHECK(std::abs(trianglesArea(d, Vec3::UnitZ()) - 4.0 * kPi) < kSag * 4.0 * kPi);

    // A concave one: a comb with three teeth.
    RegionLoop comb;
    const std::vector<Vec3> p{Vec3(0, 0, 0), Vec3(5, 0, 0), Vec3(5, 3, 0), Vec3(4, 3, 0),
                              Vec3(4, 1, 0), Vec3(3, 1, 0), Vec3(3, 3, 0), Vec3(2, 3, 0),
                              Vec3(2, 1, 0), Vec3(1, 1, 0), Vec3(1, 3, 0), Vec3(0, 3, 0)};
    for (std::size_t i = 0; i < p.size(); ++i) {
        comb.push_back({.shape = LineEntity{.start = p[i], .end = p[(i + 1) % p.size()]}});
    }
    const RegionEntity teeth{.loops = {comb}};
    const auto c = fem::geom::regionTriangles(teeth, kSag);
    CHECK(faces(c, Vec3::UnitZ()));
    CHECK(same(trianglesArea(c, Vec3::UnitZ()), 5.0 + 3.0 * 2.0));

    // Facing -X, in the plane x = 2.
    const RegionEntity side{
        .normal = -Vec3::UnitX(),
        .loops = {{{.shape = CircleEntity{
                        .center = Vec3(2, 0, 0), .radius = 1.0, .normal = -Vec3::UnitX()}}}}};
    const auto s = fem::geom::regionTriangles(side, kSag);
    CHECK(faces(s, -Vec3::UnitX()));
    CHECK(std::abs(trianglesArea(s, -Vec3::UnitX()) - kPi) < kSag * 2.0 * kPi);
}
