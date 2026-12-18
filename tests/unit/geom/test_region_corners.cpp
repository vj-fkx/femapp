#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/region.hpp>
#include <fem/geom/region_corners.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <variant>
#include <vector>

// Feature 021, T01 and T02 (design §4, §5.1, §5.2, §5.9, ADR 0020;
// REQ-021-01 to 04, 23): the mesh options of a region and its corners and
// sides.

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
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::LoopPlace;
using fem::geom::RegionCorners;
using fem::geom::RegionEdge;
using fem::geom::RegionElement;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::RegionSide;
using fem::geom::Similarity;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr double kTol = 1e-9;

bool near(const Vec3& a, const Vec3& b, double tol = 1e-9)
{
    return (a - b).norm() <= tol * std::max(1.0, b.norm());
}

// A closed polygon of lines through `points`, counterclockwise about +Z.
RegionLoop polygon(const std::vector<Vec3>& points)
{
    RegionLoop loop;
    for (std::size_t i = 0; i < points.size(); ++i) {
        loop.push_back(RegionEdge{
            .shape = LineEntity{.start = points[i], .end = points[(i + 1) % points.size()]}});
    }
    return loop;
}

RegionEntity regionOf(std::vector<RegionLoop> loops)
{
    return RegionEntity{.normal = Vec3::UnitZ(), .loops = std::move(loops)};
}

RegionEntity rectangle()
{
    return regionOf({polygon({Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(0, 2, 0)})});
}

// The quarter of the ring 1 <= r <= 2 in the first quadrant: the line on
// the x axis, the outer arc, the line on the y axis, the inner arc back.
RegionEntity sector()
{
    RegionLoop loop;
    loop.push_back(RegionEdge{.shape = LineEntity{.start = Vec3(1, 0, 0), .end = Vec3(2, 0, 0)}});
    loop.push_back(RegionEdge{
        .shape = ArcEntity{.center = Vec3::Zero(), .radius = 2.0, .endAngle = kPi / 2.0}});
    loop.push_back(RegionEdge{.shape = LineEntity{.start = Vec3(0, 2, 0), .end = Vec3(0, 1, 0)}});
    loop.push_back(
        RegionEdge{.shape = ArcEntity{.center = Vec3::Zero(), .radius = 1.0, .endAngle = kPi / 2.0},
                   .reversed = true});
    return regionOf({loop});
}

std::vector<Vec3> pointsOf(const RegionCorners& corners)
{
    std::vector<Vec3> out;
    out.reserve(corners.corners.size());
    for (const LoopPlace& place : corners.corners) {
        out.push_back(place.point);
    }
    return out;
}

bool samePoints(const std::vector<Vec3>& a, const std::vector<Vec3>& b)
{
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (!near(a[i], b[i])) {
            return false;
        }
    }
    return true;
}

Entity entityOf(RegionEntity region, EntityId id = EntityId{1})
{
    return Entity{.id = id, .shape = std::move(region)};
}

const RegionEntity& regionIn(const Entity& entity)
{
    return std::get<RegionEntity>(entity.shape);
}

} // namespace

// --- T01: the options -------------------------------------------------------

TEST_CASE("a region has the default mesh options", "[region][corners]")
{
    const RegionEntity region = rectangle();
    CHECK(region.mesh.corners.empty());
    CHECK_FALSE(region.mesh.divisions.has_value());
    CHECK(region.mesh.element == RegionElement::Quad);

    // REQ-021-25: the options compare as a value (the loops have no ==).
    fem::geom::RegionMeshOptions other;
    CHECK(other == region.mesh);
    other.element = RegionElement::Tri;
    CHECK_FALSE(other == region.mesh);
    other = {};
    other.divisions = std::array{3, 2};
    CHECK_FALSE(other == region.mesh);
    other = {};
    other.corners = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0)};
    CHECK_FALSE(other == region.mesh);

    // REQ-022-01, 02 (ADR 0021): free by default, with no size of its own.
    CHECK(region.mesh.method == fem::geom::RegionMethod::Free);
    CHECK_FALSE(region.mesh.size.has_value());
    other = {};
    other.method = fem::geom::RegionMethod::Structured;
    CHECK_FALSE(other == region.mesh);
    other = {};
    other.size = 0.5;
    CHECK_FALSE(other == region.mesh);
}

TEST_CASE("the picked corners go with the region", "[region][corners]")
{
    RegionEntity region = rectangle();
    region.mesh.corners = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(0, 2, 0)};
    region.mesh.divisions = std::array{4, 2};
    region.mesh.element = RegionElement::Tri;
    region.mesh.method = fem::geom::RegionMethod::Structured;
    region.mesh.size = 0.4;
    const Entity entity = entityOf(region);

    // MOVE, and COPY (a copy is the entity moved with a new id).
    const Entity moved = fem::geom::translated(entity, Vec3(10, -3, 0), EntityId{2});
    const RegionEntity& m = regionIn(moved);
    CHECK(near(m.mesh.corners[0], Vec3(10, -3, 0)));
    CHECK(near(m.mesh.corners[2], Vec3(14, -1, 0)));
    CHECK(m.mesh.divisions == region.mesh.divisions);
    CHECK(m.mesh.element == RegionElement::Tri);
    CHECK(fem::geom::regionCorners(m, kTol).source == RegionCorners::Source::Picked);

    // ROTATE.
    const Entity turned =
        fem::geom::transformed(entity, Similarity::rotationZ(Vec3::Zero(), kPi / 2.0), EntityId{3});
    const RegionEntity& t = regionIn(turned);
    CHECK(near(t.mesh.corners[1], Vec3(0, 4, 0)));
    const RegionCorners tc = fem::geom::regionCorners(t, kTol);
    CHECK(tc.source == RegionCorners::Source::Picked);
    CHECK_FALSE(tc.pickedOffLoop);

    // MIRROR: the loop is walked the other way, the corners still on it.
    const auto mirror = Similarity::mirror(Vec3(5, 0, 0), Vec3(5, 1, 0), kTol);
    REQUIRE(mirror.has_value());
    const Entity mirrored = fem::geom::transformed(entity, checked(mirror), EntityId{4});
    const RegionEntity& r = regionIn(mirrored);
    CHECK(near(r.mesh.corners[1], Vec3(6, 0, 0)));
    const RegionCorners rc = fem::geom::regionCorners(r, kTol);
    CHECK(rc.source == RegionCorners::Source::Picked);
    CHECK(rc.corners.size() == 4);

    // SCALE.
    const Entity scaled =
        fem::geom::transformed(entity, Similarity::scaling(Vec3::Zero(), 2.5), EntityId{5});
    const RegionEntity& s = regionIn(scaled);
    CHECK(near(s.mesh.corners[2], Vec3(10, 5, 0)));
    // REQ-022-02: the size is a length; MOVE and ROTATE keep it, SCALE scales it.
    CHECK(m.mesh.size == 0.4);
    CHECK(m.mesh.method == fem::geom::RegionMethod::Structured);
    CHECK(t.mesh.size == 0.4);
    REQUIRE(s.mesh.size.has_value());
    CHECK(std::abs(s.mesh.size.value_or(0.0) - 1.0) < 1e-12);
    CHECK(fem::geom::regionCorners(s, kTol).source == RegionCorners::Source::Picked);
}

TEST_CASE("REGION and the booleans make regions with the default options", "[region][corners]")
{
    Drawing drawing;
    DrawingEdit edit;
    const std::vector<Vec3> square{Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 2, 0), Vec3(0, 2, 0)};
    std::vector<EntityId> ids;
    for (std::size_t i = 0; i < square.size(); ++i) {
        const EntityId id = drawing.nextId();
        ids.push_back(id);
        edit.added.push_back(
            {.id = id, .shape = LineEntity{.start = square[i], .end = square[(i + 1) % 4]}});
    }
    drawing.apply(edit);
    const auto build = fem::geom::buildRegions(drawing, ids);
    REQUIRE(build.regions.size() == 1);
    CHECK(build.regions[0].mesh == fem::geom::RegionMeshOptions{});

    RegionEntity a = rectangle();
    a.mesh.divisions = std::array{2, 2};
    a.mesh.element = RegionElement::Tri;
    RegionEntity b =
        regionOf({polygon({Vec3(4, 0, 0), Vec3(6, 0, 0), Vec3(6, 2, 0), Vec3(4, 2, 0)})});
    b.mesh.corners = {Vec3(4, 0, 0), Vec3(6, 0, 0), Vec3(6, 2, 0)};
    const std::vector<RegionEntity> both{a, b};
    const auto joined = fem::geom::regionBoolean(fem::geom::RegionBoolean::Union, both, {}, kTol);
    REQUIRE(joined.has_value());
    REQUIRE(joined->size() == 1);
    CHECK(joined->front().mesh == fem::geom::RegionMeshOptions{});
}

// --- T02: the automatic corners ---------------------------------------------

TEST_CASE("the automatic corners of four-sided regions", "[region][corners]")
{
    const RegionCorners r = fem::geom::regionCorners(rectangle(), kTol);
    CHECK(r.problem == RegionCorners::Problem::None);
    CHECK(r.source == RegionCorners::Source::Automatic);
    CHECK_FALSE(r.pickedOffLoop);
    CHECK(r.automaticCount == 4);
    CHECK(samePoints(pointsOf(r), {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(0, 2, 0)}));

    const RegionEntity trapezoid =
        regionOf({polygon({Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(3, 2, 0), Vec3(1, 2, 0)})});
    const RegionCorners t = fem::geom::regionCorners(trapezoid, kTol);
    CHECK(t.problem == RegionCorners::Problem::None);
    CHECK(samePoints(pointsOf(t), {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(3, 2, 0), Vec3(1, 2, 0)}));

    // The sector: corners where the arcs meet the lines.
    const RegionCorners s = fem::geom::regionCorners(sector(), kTol);
    CHECK(s.problem == RegionCorners::Problem::None);
    CHECK(samePoints(pointsOf(s), {Vec3(1, 0, 0), Vec3(2, 0, 0), Vec3(0, 2, 0), Vec3(0, 1, 0)}));
    const std::vector<RegionSide> sides = fem::geom::regionSides(sector(), s);
    REQUIRE(sides.size() == 4);
    CHECK(std::abs(sides[0].length - 1.0) < 1e-12);
    CHECK(std::abs(sides[1].length - kPi) < 1e-12);
    CHECK(std::abs(sides[3].length - kPi / 2.0) < 1e-12);
    // The inner arc is walked backwards, from (0, 1) to (1, 0).
    const double c = std::sqrt(0.5);
    CHECK(near(fem::geom::sidePoint(sides[3], kPi / 4.0), Vec3(c, c, 0)));
    CHECK(near(fem::geom::sidePoint(sides[3], kPi / 8.0),
               Vec3(std::cos(3.0 * kPi / 8.0), std::sin(3.0 * kPi / 8.0), 0)));
    CHECK(near(fem::geom::sidePoint(sides[1], kPi / 2.0), Vec3(2 * c, 2 * c, 0)));
    CHECK(near(sides[3].start, Vec3(0, 1, 0)));
    CHECK(near(sides[3].end, Vec3(1, 0, 0)));
}

TEST_CASE("a triangle has its apex at the sharpest corner", "[region][corners]")
{
    // Interior angles: 90 degrees at (0,0), 14 at (4,0), 76 at (0,1).
    const RegionEntity triangle =
        regionOf({polygon({Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(0, 1, 0)})});
    const RegionCorners t = fem::geom::regionCorners(triangle, kTol);
    CHECK(t.problem == RegionCorners::Problem::None);
    CHECK(samePoints(pointsOf(t), {Vec3(4, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 0)}));
    const std::vector<RegionSide> sides = fem::geom::regionSides(triangle, t);
    REQUIRE(sides.size() == 3);
    CHECK(std::abs(sides[0].length - std::sqrt(17.0)) < 1e-12); // apex to (0, 1)
    CHECK(std::abs(sides[1].length - 1.0) < 1e-12);             // the base
    CHECK(std::abs(sides[2].length - 4.0) < 1e-12);             // back to the apex
}

TEST_CASE("too few, too many corners and holes", "[region][corners]")
{
    const RegionEntity circle = regionOf({RegionLoop{RegionEdge{.shape = CircleEntity{}}}});
    const RegionCorners c = fem::geom::regionCorners(circle, kTol);
    CHECK(c.problem == RegionCorners::Problem::TooFew);
    CHECK(c.automaticCount == 0);
    CHECK(fem::geom::regionSides(circle, c).empty());

    std::vector<Vec3> hexagon;
    hexagon.reserve(6);
    for (int k = 0; k < 6; ++k) {
        hexagon.emplace_back(std::cos(k * kPi / 3.0), std::sin(k * kPi / 3.0), 0.0);
    }
    const RegionCorners h = fem::geom::regionCorners(regionOf({polygon(hexagon)}), kTol);
    CHECK(h.problem == RegionCorners::Problem::TooMany);
    CHECK(h.automaticCount == 6);

    // A rectangle with a vertex on top that turns by 29 degrees: not a
    // corner; by 31 degrees: a fifth corner.
    const auto bent = [](double degrees) {
        const double h2 = 2.0 * std::tan(degrees / 2.0 * kPi / 180.0);
        return regionOf({polygon(
            {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0), Vec3(2, 2 + h2, 0), Vec3(0, 2, 0)})});
    };
    const RegionCorners b29 = fem::geom::regionCorners(bent(29.0), kTol);
    CHECK(b29.problem == RegionCorners::Problem::None);
    CHECK(b29.automaticCount == 4);
    const RegionCorners b31 = fem::geom::regionCorners(bent(31.0), kTol);
    CHECK(b31.problem == RegionCorners::Problem::TooMany);
    CHECK(b31.automaticCount == 5);

    const RegionEntity holed =
        regionOf({polygon({Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 4, 0), Vec3(0, 4, 0)}),
                  polygon({Vec3(1, 1, 0), Vec3(1, 2, 0), Vec3(2, 2, 0), Vec3(2, 1, 0)})});
    CHECK(fem::geom::regionCorners(holed, kTol).problem == RegionCorners::Problem::Holes);
}

// --- T02: the picked corners ------------------------------------------------

TEST_CASE("picked corners, in the middle of an edge, split the sides", "[region][corners]")
{
    RegionEntity region = rectangle();
    // Picked out of the order of the walk: ordered from the first picked.
    region.mesh.corners = {Vec3(0, 2, 0), Vec3(2, 0, 0), Vec3(4, 2, 0)};
    const RegionCorners p = fem::geom::regionCorners(region, kTol);
    CHECK(p.problem == RegionCorners::Problem::None);
    CHECK(p.source == RegionCorners::Source::Picked);
    CHECK(p.automaticCount == 4);
    CHECK(samePoints(pointsOf(p), {Vec3(0, 2, 0), Vec3(2, 0, 0), Vec3(4, 2, 0)}));

    const std::vector<RegionSide> sides = fem::geom::regionSides(region, p);
    REQUIRE(sides.size() == 3);
    // (0,2) down to (0,0), then half the bottom to (2,0).
    CHECK(sides[0].pieces.size() == 2);
    CHECK(std::abs(sides[0].length - 4.0) < 1e-12);
    CHECK(near(fem::geom::sidePoint(sides[0], 1.0), Vec3(0, 1, 0)));
    CHECK(near(fem::geom::sidePoint(sides[0], 3.0), Vec3(1, 0, 0)));
    // (2,0) to (4,0), then up to (4,2).
    CHECK(std::abs(sides[1].length - 4.0) < 1e-12);
    CHECK(near(fem::geom::sidePoint(sides[1], 3.0), Vec3(4, 1, 0)));
    CHECK(near(fem::geom::sidePoint(sides[1], 0.0), Vec3(2, 0, 0)));
    CHECK(near(fem::geom::sidePoint(sides[1], 4.0), Vec3(4, 2, 0)));
    // The top, back to (0, 2).
    CHECK(std::abs(sides[2].length - 4.0) < 1e-12);
    CHECK(near(fem::geom::sidePoint(sides[2], 1.0), Vec3(3, 2, 0)));

    // Four picked on a circle: four sides of a quarter each.
    RegionEntity disc = regionOf({RegionLoop{RegionEdge{.shape = CircleEntity{.radius = 2.0}}}});
    disc.mesh.corners = {Vec3(0, -2, 0), Vec3(2, 0, 0), Vec3(0, 2, 0), Vec3(-2, 0, 0)};
    const RegionCorners d = fem::geom::regionCorners(disc, kTol);
    REQUIRE(d.problem == RegionCorners::Problem::None);
    const std::vector<RegionSide> quarters = fem::geom::regionSides(disc, d);
    REQUIRE(quarters.size() == 4);
    for (const RegionSide& q : quarters) {
        CHECK(std::abs(q.length - kPi) < 1e-9);
    }
    const double c = std::numbers::sqrt2;
    CHECK(near(fem::geom::sidePoint(quarters[0], kPi / 2.0), Vec3(c, -c, 0)));
    CHECK(near(fem::geom::sidePoint(quarters[3], kPi / 2.0), Vec3(-c, -c, 0)));
}

TEST_CASE("picked corners off the loop fall back to the automatic ones", "[region][corners]")
{
    RegionEntity region = rectangle();
    region.mesh.corners = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(2, 1, 0)};
    const RegionCorners r = fem::geom::regionCorners(region, kTol);
    CHECK(r.pickedOffLoop);
    CHECK(r.source == RegionCorners::Source::Automatic);
    CHECK(r.problem == RegionCorners::Problem::None);
    CHECK(r.corners.size() == 4);

    // Within ten times the tolerance it is on the loop.
    region.mesh.corners = {Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2 + 5e-9, 0)};
    const RegionCorners close = fem::geom::regionCorners(region, kTol);
    CHECK_FALSE(close.pickedOffLoop);
    CHECK(close.source == RegionCorners::Source::Picked);

    // Two picked at the same place, or two picked only: not valid.
    region.mesh.corners = {Vec3(0, 0, 0), Vec3(0, 0, 0), Vec3(4, 2, 0)};
    CHECK(fem::geom::regionCorners(region, kTol).pickedOffLoop);
    region.mesh.corners = {Vec3(0, 0, 0), Vec3(4, 2, 0)};
    CHECK(fem::geom::regionCorners(region, kTol).pickedOffLoop);
}
