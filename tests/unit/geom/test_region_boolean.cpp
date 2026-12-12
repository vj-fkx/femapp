#include "detail/occt_region.hpp"

#include <fem/geom/region.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>

// Feature 019, T17 and T18 (design §5.8, ADR 0017; REQ-019-16 to 18, 31,
// NFR-019-02): the regions through OpenCASCADE.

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
using fem::geom::BooleanProblem;
using fem::geom::CircleEntity;
using fem::geom::EllipseEntity;
using fem::geom::LineEntity;
using fem::geom::RegionBoolean;
using fem::geom::RegionEdge;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::SplineEntity;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr double kTol = 1e-9;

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

RegionEntity regionOf(std::vector<RegionLoop> loops)
{
    RegionEntity region{.loops = std::move(loops)};
    fem::geom::orientLoops(region);
    return region;
}

RegionEntity disk(const Vec3& center, double radius)
{
    return regionOf({{{.shape = CircleEntity{.center = center, .radius = radius}}}});
}

double areaOf(const RegionEntity& region)
{
    double sum = 0.0;
    for (const RegionLoop& loop : region.loops) {
        sum += fem::geom::signedLoopArea(loop, region.normal);
    }
    return sum;
}

double areaOf(const std::vector<RegionEntity>& regions)
{
    double sum = 0.0;
    for (const RegionEntity& r : regions) {
        sum += areaOf(r);
    }
    return sum;
}

bool same(double a, double b)
{
    return std::abs(a - b) <= 1e-9 * std::max(1.0, std::abs(b));
}

std::string kindOf(const RegionEdge& edge)
{
    return std::visit(
        [](const auto& s) -> std::string {
            using S = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<S, LineEntity>) {
                return "line";
            } else if constexpr (std::is_same_v<S, ArcEntity>) {
                return "arc";
            } else if constexpr (std::is_same_v<S, CircleEntity>) {
                return "circle";
            } else if constexpr (std::is_same_v<S, EllipseEntity>) {
                return "ellipse";
            } else {
                return "spline";
            }
        },
        edge.shape);
}

std::vector<std::string> kindsOf(const RegionLoop& loop)
{
    std::vector<std::string> kinds;
    for (const RegionEdge& edge : loop) {
        kinds.push_back(kindOf(edge));
    }
    std::ranges::sort(kinds);
    return kinds;
}

std::size_t edgeCount(const RegionEntity& region)
{
    std::size_t n = 0;
    for (const RegionLoop& loop : region.loops) {
        n += loop.size();
    }
    return n;
}

bool hasStart(const RegionLoop& loop, const Vec3& p)
{
    return std::ranges::any_of(
        loop, [&](const RegionEdge& e) { return (fem::geom::edgeStart(e) - p).norm() <= 1e-9; });
}

} // namespace

TEST_CASE("a region through OpenCASCADE and back", "[geom][region][occt]")
{
    // The outer loop: a line, an arc, a line and half an ellipse; the holes
    // a circle and a bowl of a spline closed by a line.
    const RegionLoop outer{{.shape = LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)}},
                           {.shape = ArcEntity{.center = Vec3(4, 1, 0),
                                               .radius = 1.0,
                                               .startAngle = -kPi / 2.0,
                                               .endAngle = kPi / 2.0}},
                           {.shape = LineEntity{.start = Vec3(4, 2, 0), .end = Vec3(0, 2, 0)}},
                           {.shape = EllipseEntity{.center = Vec3(0, 1, 0),
                                                   .majorAxis = Vec3(0, 1, 0),
                                                   .ratio = 0.5,
                                                   .startParameter = 0.0,
                                                   .endParameter = kPi}}};
    const RegionLoop round{{.shape = CircleEntity{.center = Vec3(1, 1, 0), .radius = 0.3}}};
    const RegionLoop bowl{
        {.shape =
             SplineEntity{.degree = 2,
                          .controlPoints = {Vec3(2.5, 1.2, 0), Vec3(3, 0.4, 0), Vec3(3.5, 1.2, 0)},
                          .knots = {0, 0, 0, 1, 1, 1},
                          .weights = {1, 1, 1},
                          .fitPoints = {},
                          .closed = false}},
        {.shape = LineEntity{.start = Vec3(3.5, 1.2, 0), .end = Vec3(2.5, 1.2, 0)}}};
    const RegionEntity region = regionOf({outer, round, bowl});
    const double area = areaOf(region);
    CHECK(same(area, 8.0 + kPi / 2.0 + kPi / 4.0 - 0.09 * kPi - (2.0 / 3.0) * 0.4));

    const auto back = fem::geom::detail::throughOcct(region, kTol);
    REQUIRE(back.has_value());
    REQUIRE(checked(back).loops.size() == 3);
    CHECK(same(areaOf(checked(back)), area));
    CHECK(checked(back).normal == Vec3::UnitZ());
    // The same kinds of edges and the same ends, loop by loop (a loop may
    // start at another edge).
    for (std::size_t i = 0; i < 3; ++i) {
        const RegionLoop& mine = region.loops[i];
        const auto found = std::ranges::find_if(checked(back).loops, [&](const RegionLoop& theirs) {
            return kindsOf(theirs) == kindsOf(mine);
        });
        REQUIRE(found != checked(back).loops.end());
        for (const RegionEdge& edge : mine) {
            CHECK(hasStart(*found, fem::geom::edgeStart(edge)));
        }
    }
}

TEST_CASE("UNION of two rectangles on a common side", "[geom][region][occt]")
{
    const std::vector<RegionEntity> both{regionOf({rectangle(0, 0, 2, 1)}),
                                         regionOf({rectangle(2, 0, 5, 1)})};
    const auto result = fem::geom::regionBoolean(RegionBoolean::Union, both, {}, kTol);
    REQUIRE(result.has_value());
    REQUIRE(result->size() == 1);
    CHECK(edgeCount(result->front()) == 4); // the common side is gone, and joined
    CHECK(same(areaOf(*result), 5.0));
}

TEST_CASE("SUBTRACT a circle from a square keeps the circle", "[geom][region][occt]")
{
    const std::vector<RegionEntity> square{regionOf({rectangle(0, 0, 4, 4)})};
    const std::vector<RegionEntity> hole{disk(Vec3(2, 2, 0), 1.0)};
    const auto result = fem::geom::regionBoolean(RegionBoolean::Subtract, square, hole, kTol);
    REQUIRE(result.has_value());
    REQUIRE(result->size() == 1);
    REQUIRE(result->front().loops.size() == 2);
    CHECK(kindsOf(result->front().loops[1]) == std::vector<std::string>{"circle"});
    CHECK(same(areaOf(*result), 16.0 - kPi));

    // Cut across: two parts.
    const std::vector<RegionEntity> strip{regionOf({rectangle(1, -1, 2, 5)})};
    const auto parts = fem::geom::regionBoolean(RegionBoolean::Subtract, square, strip, kTol);
    REQUIRE(parts.has_value());
    CHECK(parts->size() == 2);
    CHECK(same(areaOf(*parts), 12.0));
}

TEST_CASE("INTERSECT of two circles is a lens of two arcs", "[geom][region][occt]")
{
    const std::vector<RegionEntity> a{disk(Vec3(0, 0, 0), 1.0)};
    const std::vector<RegionEntity> b{disk(Vec3(1, 0, 0), 1.0)};
    const auto lens = fem::geom::regionBoolean(RegionBoolean::Intersect, a, b, kTol);
    REQUIRE(lens.has_value());
    REQUIRE(lens->size() == 1);
    CHECK(kindsOf(lens->front().loops.front()) == std::vector<std::string>{"arc", "arc"});
    // Two segments of 120 degrees of a unit circle.
    CHECK(same(areaOf(*lens), 2.0 * kPi / 3.0 - std::sqrt(3.0) / 2.0));

    // Apart: nothing.
    const std::vector<RegionEntity> far{disk(Vec3(5, 0, 0), 1.0)};
    const auto none = fem::geom::regionBoolean(RegionBoolean::Intersect, a, far, kTol);
    REQUIRE(none.has_value());
    CHECK(none->empty());
}

TEST_CASE("the booleans refuse regions in other planes", "[geom][region][occt]")
{
    const std::vector<RegionEntity> low{regionOf({rectangle(0, 0, 2, 2)})};
    const std::vector<RegionEntity> high{regionOf({rectangle(0, 0, 2, 2, 1.0)})};
    const auto r = fem::geom::regionBoolean(RegionBoolean::Union, low, high, kTol);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error() == BooleanProblem::NotCoplanar);

    // Facing the other way is the same plane: it is turned.
    RegionEntity down = regionOf({rectangle(1, 0, 3, 2)});
    down.normal = -Vec3::UnitZ();
    fem::geom::orientLoops(down);
    const std::vector<RegionEntity> other{down};
    const auto u = fem::geom::regionBoolean(RegionBoolean::Union, low, other, kTol);
    REQUIRE(u.has_value());
    REQUIRE(u->size() == 1);
    CHECK(u->front().normal == Vec3::UnitZ());
    CHECK(same(areaOf(*u), 6.0));
}
