// Feature 021, T03 and T04 (design §5.3 to §5.6): the structured mesh of
// regions by transfinite interpolation.

#include <fem/core/element_type.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>
#include <fem/mesher/transfinite_mesher.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

namespace {

using fem::core::ElementType;
using fem::geom::ArcEntity;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineEntity;
using fem::geom::RegionEdge;
using fem::geom::RegionElement;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::SplineEntity;
using fem::geom::Vec3;
using fem::mesher::CanonicalSide;
using fem::mesher::PlannedRegion;
using fem::mesher::Pull;
using fem::mesher::RegionGrid;
using fem::mesher::RegionLeftOut;
using fem::mesher::TransfiniteOptions;
using fem::mesher::TransfinitePlan;

constexpr double kPi = std::numbers::pi;

RegionLoop polygon(const std::vector<Vec3>& points)
{
    RegionLoop loop;
    for (std::size_t k = 0; k < points.size(); ++k) {
        loop.push_back(RegionEdge{
            .shape = LineEntity{.start = points[k], .end = points[(k + 1) % points.size()]}});
    }
    return loop;
}

EntityId addRegion(Drawing& drawing, RegionEntity region)
{
    const EntityId id = drawing.nextId();
    DrawingEdit edit;
    edit.added.push_back(Entity{.id = id, .shape = std::move(region)});
    drawing.apply(edit);
    return id;
}

TransfinitePlan planned(const Drawing& drawing, const std::vector<EntityId>& ids,
                        std::optional<double> size)
{
    const auto plan = fem::mesher::planRegions(drawing, ids, TransfiniteOptions{.size = size});
    REQUIRE(plan.has_value());
    return plan.has_value() ? *plan : TransfinitePlan{};
}

RegionGrid gridOf(const TransfinitePlan& plan, std::size_t r)
{
    REQUIRE(r < plan.regions.size());
    const auto grid = fem::mesher::regionGrid(plan, plan.regions[r]);
    REQUIRE(grid.has_value());
    return grid.has_value() ? *grid : RegionGrid{};
}

double signedArea(const Vec3& a, const Vec3& b, const Vec3& c)
{
    return 0.5 * (b - a).cross(c - a).z();
}

// NFR-021-04: every element counterclockwise with area; every interior edge
// in exactly two elements, every border edge in one; every node used once
// at least (the repeated apex nodes of a three-sided grid apart).
void checkConformity(const RegionGrid& grid, std::size_t borderEdges)
{
    REQUIRE(grid.types.size() == grid.elements.size());
    std::map<std::pair<std::int32_t, std::int32_t>, int> edges;
    std::set<std::int32_t> used;
    for (std::size_t e = 0; e < grid.elements.size(); ++e) {
        const auto& element = grid.elements[e];
        const std::size_t n = element.size();
        CHECK(n == (grid.types[e] == ElementType::Quad4 ? 4U : 3U));
        for (std::size_t k = 0; k < n; ++k) {
            const std::int32_t a = element[k];
            const std::int32_t b = element[(k + 1) % n];
            used.insert(a);
            ++edges[{std::min(a, b), std::max(a, b)}];
        }
        const auto p = [&](std::size_t k) {
            return grid.nodes[static_cast<std::size_t>(element[k])];
        };
        CHECK(signedArea(p(0), p(1), p(2)) > 0.0);
        if (n == 4) {
            CHECK(signedArea(p(0), p(2), p(3)) > 0.0);
        }
    }
    std::size_t border = 0;
    for (const auto& [edge, count] : edges) {
        CHECK(count <= 2);
        if (count == 1) {
            ++border;
        }
    }
    CHECK(border == borderEdges);
    std::size_t repeated = 0;
    for (std::size_t k = 0; k < grid.nodes.size(); ++k) {
        if (!used.contains(static_cast<std::int32_t>(k))) {
            ++repeated;
            // Only the apex column of a three-sided grid may be unused.
            CHECK(k % static_cast<std::size_t>(grid.n1 + 1) == 0);
            CHECK((grid.nodes[k] - grid.nodes[0]).norm() < 1e-12);
        }
    }
    CHECK(repeated <= static_cast<std::size_t>(grid.n2));
}

Vec3 node(const RegionGrid& grid, int i, int j)
{
    return grid.nodes[static_cast<std::size_t>(i) +
                      static_cast<std::size_t>(j) * static_cast<std::size_t>(grid.n1 + 1)];
}

bool near(const Vec3& a, const Vec3& b, double tol = 1e-12)
{
    return (a - b).norm() <= tol * std::max(1.0, b.norm());
}

double totalArea(const RegionGrid& grid)
{
    double area = 0.0;
    for (const auto& element : grid.elements) {
        const auto p = [&](std::size_t k) {
            return grid.nodes[static_cast<std::size_t>(element[k])];
        };
        area += signedArea(p(0), p(1), p(2));
        if (element.size() == 4) {
            area += signedArea(p(0), p(2), p(3));
        }
    }
    return area;
}

// The bilinear grid of a parallelogram from the corners of the grid.
void checkBilinear(const RegionGrid& grid)
{
    const Vec3 c00 = node(grid, 0, 0);
    const Vec3 c10 = node(grid, grid.n1, 0);
    const Vec3 c01 = node(grid, 0, grid.n2);
    for (int j = 0; j <= grid.n2; ++j) {
        for (int i = 0; i <= grid.n1; ++i) {
            const Vec3 expected = c00 + (static_cast<double>(i) / grid.n1) * (c10 - c00) +
                                  (static_cast<double>(j) / grid.n2) * (c01 - c00);
            INFO("node " << i << ", " << j);
            CHECK(near(node(grid, i, j), expected));
        }
    }
}

} // namespace

// --- T03: one region ------------------------------------------------------

TEST_CASE("a rectangle and a parallelogram give their exact grids", "[mesher][transfinite]")
{
    Drawing drawing;
    const EntityId rectangle =
        addRegion(drawing, RegionEntity{.loops = {polygon({Vec3(0, 0, 0), Vec3(4, 0, 0),
                                                           Vec3(4, 2, 0), Vec3(0, 2, 0)})}});
    const EntityId parallelogram = addRegion(
        drawing, RegionEntity{.loops = {polygon({Vec3(10, 0, 0), Vec3(14, 0, 0), Vec3(14.5, 1.5, 0),
                                                 Vec3(10.5, 1.5, 0)})}});
    const TransfinitePlan plan = planned(drawing, {rectangle, parallelogram}, 1.0);
    REQUIRE(plan.regions.size() == 2);
    CHECK(plan.leftOut.empty());
    for (std::size_t r = 0; r < 2; ++r) {
        const RegionGrid grid = gridOf(plan, r);
        // REQ-021-06: 4 along the long sides, 2 along the short ones.
        const std::array<int, 2> divisions = plan.regions[r].summary.divisions;
        CHECK(std::min(divisions[0], divisions[1]) == 2);
        CHECK(std::max(divisions[0], divisions[1]) == 4);
        CHECK(grid.n1 == divisions[0]);
        CHECK(grid.n2 == divisions[1]);
        CHECK(grid.elements.size() == 8);
        CHECK(
            std::ranges::all_of(grid.types, [](ElementType t) { return t == ElementType::Quad4; }));
        checkBilinear(grid);
        checkConformity(grid, 12);
        CHECK(std::abs(totalArea(grid) - (r == 0 ? 8.0 : 6.0)) < 1e-12);
        CHECK_FALSE(plan.regions[r].summary.propagated);
        CHECK_FALSE(plan.regions[r].summary.pickedCorners);
    }
}

TEST_CASE("without a size a region is one element", "[mesher][transfinite]")
{
    Drawing drawing;
    const EntityId id =
        addRegion(drawing, RegionEntity{.loops = {polygon({Vec3(0, 0, 0), Vec3(4, 0, 0),
                                                           Vec3(4, 2, 0), Vec3(0, 2, 0)})}});
    const TransfinitePlan plan = planned(drawing, {id}, std::nullopt);
    const RegionGrid grid = gridOf(plan, 0);
    CHECK(grid.n1 == 1);
    CHECK(grid.n2 == 1);
    CHECK(grid.elements.size() == 1);
}

TEST_CASE("an annular sector gives the polar grid", "[mesher][transfinite]")
{
    Drawing drawing;
    RegionLoop loop;
    loop.push_back(RegionEdge{.shape = LineEntity{.start = Vec3(1, 0, 0), .end = Vec3(2, 0, 0)}});
    loop.push_back(RegionEdge{
        .shape = ArcEntity{
            .center = Vec3::Zero(), .radius = 2.0, .startAngle = 0.0, .endAngle = kPi / 2.0}});
    loop.push_back(RegionEdge{.shape = LineEntity{.start = Vec3(0, 2, 0), .end = Vec3(0, 1, 0)}});
    loop.push_back(RegionEdge{.shape = ArcEntity{.center = Vec3::Zero(),
                                                 .radius = 1.0,
                                                 .startAngle = 0.0,
                                                 .endAngle = kPi / 2.0},
                              .reversed = true});
    const EntityId id = addRegion(drawing, RegionEntity{.loops = {loop}});
    const TransfinitePlan plan = planned(drawing, {id}, 0.25);
    REQUIRE(plan.regions.size() == 1);
    const RegionGrid grid = gridOf(plan, 0);
    checkConformity(grid, 2 * static_cast<std::size_t>(grid.n1 + grid.n2));
    // NFR-021-02: every node at r = 1 + k / nr and theta = m (pi / 2) / nt.
    const auto polar = [&](int nr, int nt) {
        for (const Vec3& p : grid.nodes) {
            const double r = std::hypot(p.x(), p.y());
            const double theta = std::atan2(p.y(), p.x());
            const double k = (r - 1.0) * nr;
            const double m = theta / (kPi / 2.0) * nt;
            if (std::abs(k - std::round(k)) > 1e-11 || std::abs(m - std::round(m)) > 1e-11 ||
                std::abs(p.z()) > 1e-12) {
                return false;
            }
        }
        return true;
    };
    CHECK((polar(grid.n1, grid.n2) || polar(grid.n2, grid.n1)));
    // The outer arc is about 3.14 long, the radial sides 1: 13 and 4.
    CHECK(std::max(grid.n1, grid.n2) == 13);
    CHECK(std::min(grid.n1, grid.n2) == 4);
    CHECK(std::abs(totalArea(grid) - 0.75 * kPi) < 0.01);
}

TEST_CASE("Tri3 splits each quadrilateral by its shorter diagonal", "[mesher][transfinite]")
{
    Drawing drawing;
    RegionEntity sheared{
        .loops = {polygon({Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(6, 2, 0), Vec3(2, 2, 0)})}};
    sheared.mesh.element = RegionElement::Tri;
    const EntityId id = addRegion(drawing, sheared);
    const TransfinitePlan plan = planned(drawing, {id}, 1.0);
    const RegionGrid grid = gridOf(plan, 0);
    CHECK(std::ranges::all_of(grid.types, [](ElementType t) { return t == ElementType::Tri3; }));
    CHECK(grid.elements.size() == 2 * static_cast<std::size_t>(grid.n1 * grid.n2));
    checkConformity(grid, 2 * static_cast<std::size_t>(grid.n1 + grid.n2));
    // Every cell is the same parallelogram: its two diagonals.
    const Vec3 e1 = node(grid, 1, 0) - node(grid, 0, 0);
    const Vec3 e2 = node(grid, 0, 1) - node(grid, 0, 0);
    const double shorter = std::min((e1 + e2).norm(), (e2 - e1).norm());
    const double longer = std::max((e1 + e2).norm(), (e2 - e1).norm());
    REQUIRE(longer > shorter * 1.01);
    for (const auto& element : grid.elements) {
        bool hasShorter = false;
        for (std::size_t k = 0; k < 3; ++k) {
            const double length = (grid.nodes[static_cast<std::size_t>(element[k])] -
                                   grid.nodes[static_cast<std::size_t>(element[(k + 1) % 3])])
                                      .norm();
            CHECK(std::abs(length - longer) > 1e-9);
            hasShorter = hasShorter || std::abs(length - shorter) < 1e-9;
        }
        CHECK(hasShorter);
    }
}

TEST_CASE("a three-sided region has a row of Tri3 at its apex", "[mesher][transfinite]")
{
    Drawing drawing;
    // Angles: 90 at the origin, 18.4 at (6, 0) (the apex), 71.6 at (0, 2).
    const EntityId id = addRegion(
        drawing, RegionEntity{.loops = {polygon({Vec3(0, 0, 0), Vec3(6, 0, 0), Vec3(0, 2, 0)})}});
    const TransfinitePlan plan = planned(drawing, {id}, 1.0);
    REQUIRE(plan.regions.size() == 1);
    CHECK(plan.regions[0].summary.sides == 3);
    const RegionGrid grid = gridOf(plan, 0);
    CHECK(near(node(grid, 0, 0), Vec3(6, 0, 0)));
    // The sides at the apex are about 6 and 6.3 long, the base 2.
    CHECK(grid.n1 == 7);
    CHECK(grid.n2 == 2);
    const auto tris = std::ranges::count(grid.types, ElementType::Tri3);
    const auto quads = std::ranges::count(grid.types, ElementType::Quad4);
    CHECK(tris == grid.n2);
    CHECK(quads == static_cast<std::ptrdiff_t>((grid.n1 - 1) * grid.n2));
    checkConformity(grid,
                    2 * static_cast<std::size_t>(grid.n1) + static_cast<std::size_t>(grid.n2));
    CHECK(std::abs(totalArea(grid) - 6.0) < 1e-12);

    // The same in Tri3.
    RegionEntity triangles = std::get<RegionEntity>(drawing.find(id)->shape);
    triangles.mesh.element = RegionElement::Tri;
    Drawing other;
    const EntityId tri = addRegion(other, triangles);
    const RegionGrid split = gridOf(planned(other, {tri}, 1.0), 0);
    CHECK(std::ranges::all_of(split.types, [](ElementType t) { return t == ElementType::Tri3; }));
    CHECK(split.elements.size() == static_cast<std::size_t>(grid.n2 + 2 * (grid.n1 - 1) * grid.n2));
    CHECK(std::abs(totalArea(split) - 6.0) < 1e-12);
}

TEST_CASE("the nodes of a spline side lie on the spline", "[mesher][transfinite]")
{
    Drawing drawing;
    const SplineEntity spline{.degree = 2,
                              .controlPoints = {Vec3(4, 2, 0), Vec3(2, 3, 0), Vec3(0, 2, 0)},
                              .knots = {0, 0, 0, 1, 1, 1}};
    RegionLoop loop = polygon({Vec3(0, 2, 0), Vec3(0, 0, 0), Vec3(4, 0, 0), Vec3(4, 2, 0)});
    loop.pop_back(); // (4, 2) to (0, 2): the spline instead
    loop.push_back(RegionEdge{.shape = spline});
    const EntityId id = addRegion(drawing, RegionEntity{.loops = {loop}});
    const TransfinitePlan plan = planned(drawing, {id}, 0.5);
    REQUIRE(plan.regions.size() == 1);
    const auto curve = fem::geom::curveOf(Entity{.id = {}, .shape = spline});
    REQUIRE(curve != nullptr);
    const auto onSpline = std::ranges::find_if(plan.sides, [](const CanonicalSide& side) {
        return std::ranges::any_of(side.side.pieces, [](const auto& piece) {
            return std::holds_alternative<SplineEntity>(piece.shape);
        });
    });
    REQUIRE(onSpline != plan.sides.end());
    // REQ-021-08: on the curve, evenly by arc length.
    const std::size_t n = onSpline->nodes.size() - 1;
    for (std::size_t i = 0; i <= n; ++i) {
        CHECK(fem::geom::closestPoint(*curve, onSpline->nodes[i], 1e-12).distance < 1e-9);
        CHECK(std::abs(onSpline->at[i] - onSpline->side.length * static_cast<double>(i) /
                                             static_cast<double>(n)) < 1e-12);
    }
    const RegionGrid grid = gridOf(plan, 0);
    checkConformity(grid, 2 * static_cast<std::size_t>(grid.n1 + grid.n2));
    // Every spline node is a node of the grid.
    for (const Vec3& p : onSpline->nodes) {
        CHECK(std::ranges::any_of(grid.nodes, [&](const Vec3& q) { return near(p, q); }));
    }
}

TEST_CASE("a pulled side node bends the grid lines", "[mesher][transfinite]")
{
    Drawing drawing;
    const EntityId id =
        addRegion(drawing, RegionEntity{.loops = {polygon({Vec3(0, 0, 0), Vec3(4, 0, 0),
                                                           Vec3(4, 2, 0), Vec3(0, 2, 0)})}});
    TransfinitePlan plan = planned(drawing, {id}, 1.0);
    const auto bottom = std::ranges::find_if(plan.sides, [](const CanonicalSide& side) {
        return std::abs(side.side.start.y()) < 1e-12 && std::abs(side.side.end.y()) < 1e-12;
    });
    REQUIRE(bottom != plan.sides.end());
    const double tol = drawing.tolerance();
    CHECK(fem::mesher::pullSideNode(*bottom, Vec3(2, 0, 0), tol) == Pull::OnNode);
    CHECK(fem::mesher::pullSideNode(*bottom, Vec3(2, 0.5, 0), tol) == Pull::OffSide);
    CHECK(fem::mesher::pullSideNode(*bottom, Vec3(1.3, 0, 0), tol) == Pull::Moved);
    // The node at 1 is taken and the one at 2 is 0.8 away, more than half
    // its 0.7 element: none left.
    CHECK(fem::mesher::pullSideNode(*bottom, Vec3(1.2, 0, 0), tol) == Pull::NoNode);
    // The node at 3, 0.4 away: within half of 1.
    CHECK(fem::mesher::pullSideNode(*bottom, Vec3(3.4, 0, 0), tol) == Pull::Moved);
    const RegionGrid grid = gridOf(plan, 0);
    checkConformity(grid, 12);
    // The grid line from (1.3, 0) to (1, 2) and from (3.4, 0) to (3, 2).
    const auto has = [&](const Vec3& p) {
        return std::ranges::any_of(grid.nodes, [&](const Vec3& q) { return near(p, q); });
    };
    CHECK(has(Vec3(1.3, 0, 0)));
    CHECK(has(Vec3(1.15, 1, 0)));
    CHECK(has(Vec3(3.2, 1, 0)));
    CHECK(std::abs(totalArea(grid) - 8.0) < 1e-12);
}

TEST_CASE("regions that cannot be structured are left out", "[mesher][transfinite]")
{
    Drawing drawing;
    // REQ-021-15: a dart, concave at (2, 0.5): one quadrilateral, inverted.
    const EntityId dart =
        addRegion(drawing, RegionEntity{.loops = {polygon({Vec3(0, 0, 0), Vec3(4, 0, 0),
                                                           Vec3(4, 4, 0), Vec3(2, 0.5, 0)})}});
    // REQ-021-04: with a hole; a circle; a hexagon.
    RegionLoop hole = polygon({Vec3(11, 1, 0), Vec3(12, 1, 0), Vec3(12, 2, 0), Vec3(11, 2, 0)});
    fem::geom::reverseLoop(hole);
    const EntityId holed =
        addRegion(drawing, RegionEntity{.loops = {polygon({Vec3(10, 0, 0), Vec3(14, 0, 0),
                                                           Vec3(14, 4, 0), Vec3(10, 4, 0)}),
                                                  hole}});
    const EntityId circle = addRegion(
        drawing,
        RegionEntity{.loops = {{RegionEdge{.shape = fem::geom::CircleEntity{
                                               .center = Vec3(20, 0, 0), .radius = 1.0}}}}});
    std::vector<Vec3> hexagon;
    hexagon.reserve(6);
    for (int k = 0; k < 6; ++k) {
        hexagon.emplace_back(30 + std::cos(k * kPi / 3), std::sin(k * kPi / 3), 0.0);
    }
    const EntityId six = addRegion(drawing, RegionEntity{.loops = {polygon(hexagon)}});
    const TransfinitePlan plan = planned(drawing, {dart, holed, circle, six}, std::nullopt);
    REQUIRE(plan.regions.size() == 1);
    CHECK(plan.regions[0].id == dart);
    const auto grid = fem::mesher::regionGrid(plan, plan.regions[0]);
    REQUIRE_FALSE(grid.has_value());
    CHECK(grid.error() == RegionLeftOut::Inverted);
    REQUIRE(plan.leftOut.size() == 3);
    CHECK(plan.leftOut[0] == std::pair{holed, RegionLeftOut::Holes});
    CHECK(plan.leftOut[1] == std::pair{circle, RegionLeftOut::TooFewCorners});
    CHECK(plan.leftOut[2] == std::pair{six, RegionLeftOut::TooManyCorners});
}

TEST_CASE("degenerate shapes that still mesh", "[mesher][transfinite]")
{
    Drawing drawing;
    // A side of 1e-6 (both of its corners turn by 45 degrees).
    const EntityId tiny =
        addRegion(drawing, RegionEntity{.loops = {polygon({Vec3(0, 0, 0), Vec3(4, 0, 0),
                                                           Vec3(2, 2, 0), Vec3(2 - 1e-6, 2, 0)})}});
    // A corner that turns by just over 30 degrees (30.96 at (14, 0)).
    const EntityId shallow =
        addRegion(drawing, RegionEntity{.loops = {polygon({Vec3(10, 0, 0), Vec3(14, 0, 0),
                                                           Vec3(18, 2.4, 0), Vec3(10, 3, 0)})}});
    // A vertex turning less than 30 degrees inside a side: not a corner.
    const EntityId kinked = addRegion(
        drawing, RegionEntity{.loops = {polygon({Vec3(20, 0, 0), Vec3(22, -0.1, 0), Vec3(24, 0, 0),
                                                 Vec3(24, 2, 0), Vec3(20, 2, 0)})}});
    const TransfinitePlan plan = planned(drawing, {tiny, shallow, kinked}, 0.5);
    REQUIRE(plan.regions.size() == 3);
    for (std::size_t r = 0; r < 3; ++r) {
        INFO("region " << r);
        const RegionGrid grid = gridOf(plan, r);
        checkConformity(grid, 2 * static_cast<std::size_t>(grid.n1 + grid.n2));
    }
    CHECK(plan.regions[2].summary.sides == 4);
    // The kink is a node of the bottom side only if the division falls
    // there; the bottom nodes lie on the two lines.
    const RegionGrid kink = gridOf(plan, 2);
    for (const Vec3& p : kink.nodes) {
        CHECK(p.y() >= -0.1 - 1e-12);
    }
}

// --- T04: shared sides ----------------------------------------------------

namespace {

// A = the unit square; B = a trapezoid on its right, with a left side (the
// shared one, walked downwards by B) of 1 and a right side of 3.
struct Strip
{
    Drawing drawing;
    EntityId a{};
    EntityId b{};

    explicit Strip(std::optional<std::array<int, 2>> ownA = std::nullopt,
                   std::optional<std::array<int, 2>> ownB = std::nullopt)
    {
        RegionEntity square{
            .loops = {polygon({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0)})}};
        square.mesh.divisions = ownA;
        RegionEntity trapezoid{
            .loops = {polygon({Vec3(1, 0, 0), Vec3(2, -1, 0), Vec3(2, 2, 0), Vec3(1, 1, 0)})}};
        trapezoid.mesh.divisions = ownB;
        a = addRegion(drawing, square);
        b = addRegion(drawing, trapezoid);
    }
};

} // namespace

TEST_CASE("shared sides carry the divisions along the chain", "[mesher][transfinite]")
{
    const Strip strip;
    const TransfinitePlan plan = planned(strip.drawing, {strip.a, strip.b}, 1.0);
    REQUIRE(plan.regions.size() == 2);
    const PlannedRegion& a = plan.regions[0];
    const PlannedRegion& b = plan.regions[1];
    // 4 + 4 sides, one shared: 7 canonical sides.
    CHECK(plan.sides.size() == 7);
    std::optional<std::size_t> shared;
    for (const auto& [index, reversed] : a.sides) {
        for (const auto& [other, otherReversed] : b.sides) {
            if (index == other) {
                shared = index;
                CHECK(reversed != otherReversed); // walked the other way
            }
        }
    }
    REQUIRE(shared.has_value());
    // REQ-021-09: B's right side of 3 gives 3 to the shared side and so to
    // A's sides of 1 in that direction.
    CHECK(plan.sides[shared.value_or(0)].nodes.size() == 4);
    CHECK(std::ranges::count(a.summary.divisions, 3) >= 1);
    CHECK(a.summary.propagated);
    CHECK_FALSE(b.summary.propagated);
    const RegionGrid ga = gridOf(plan, 0);
    const RegionGrid gb = gridOf(plan, 1);
    checkConformity(ga, 2 * static_cast<std::size_t>(ga.n1 + ga.n2));
    checkConformity(gb, 2 * static_cast<std::size_t>(gb.n1 + gb.n2));
    // The same nodes on x = 1.
    for (const Vec3& p : plan.sides[shared.value_or(0)].nodes) {
        CHECK(std::ranges::any_of(ga.nodes, [&](const Vec3& q) { return near(p, q); }));
        CHECK(std::ranges::any_of(gb.nodes, [&](const Vec3& q) { return near(p, q); }));
    }
    // Own divisions on one region go to the chain.
    const Strip own(std::array<int, 2>{5, 5});
    const TransfinitePlan ownPlan = planned(own.drawing, {own.a, own.b}, 1.0);
    REQUIRE(ownPlan.regions.size() == 2);
    CHECK(std::ranges::count(ownPlan.regions[1].summary.divisions, 5) >= 1);
}

TEST_CASE("different own divisions along a chain are refused", "[mesher][transfinite]")
{
    const Strip strip(std::array<int, 2>{2, 2}, std::array<int, 2>{5, 5});
    const auto plan = fem::mesher::planRegions(strip.drawing, std::vector{strip.a, strip.b},
                                               TransfiniteOptions{.size = 1.0});
    REQUIRE_FALSE(plan.has_value());
    REQUIRE(plan.error().size() == 1);
    const auto& conflict = plan.error().front();
    CHECK(((conflict.first == strip.a && conflict.second == strip.b) ||
           (conflict.first == strip.b && conflict.second == strip.a)));
    CHECK(near(conflict.at, Vec3(1, 0.5, 0), 1e-9));
}
