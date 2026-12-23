// Feature 029, T02 (REQ-029-03): sweepChart, where a point of a swept solid
// comes from (sweepPoint inverted).

#include <fem/geom/drawing.hpp>
#include <fem/geom/sweep.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <numbers>
#include <vector>

using namespace fem::geom;
using Catch::Approx;

namespace {

constexpr double kTol = 1e-6;
constexpr double kPi = std::numbers::pi;

RegionLoop polygon(const std::vector<Vec3>& points)
{
    RegionLoop loop;
    for (std::size_t i = 0; i < points.size(); ++i) {
        loop.push_back(
            {.shape = LineEntity{.start = points[i], .end = points[(i + 1) % points.size()]}});
    }
    return loop;
}

// A square 1..3 x 0..2 of the plane z = 1.
RegionEntity square()
{
    return RegionEntity{
        .loops = {polygon({{1.0, 0.0, 1.0}, {3.0, 0.0, 1.0}, {3.0, 2.0, 1.0}, {1.0, 2.0, 1.0}})}};
}

SweepShape sweepOf(const RegionSweep& sweep)
{
    RegionEntity region = square();
    region.mesh.sweep = sweep;
    auto shape = regionSweep(region, kTol);
    REQUIRE(shape);
    return *shape;
}

// sweepPoint then sweepChart gives the start and the fraction back.
void checkRoundTrip(const SweepShape& sweep, const Vec3& start, double fraction)
{
    const Vec3 point = sweepPoint(sweep, start, fraction);
    const auto chart = sweepChart(sweep, point, fraction, kTol);
    REQUIRE(chart);
    if (chart) {
        CHECK((chart->section - start).norm() < 1e-12);
        CHECK(chart->fraction == Approx(fraction).margin(1e-12));
        CHECK((sweepPoint(sweep, chart->section, chart->fraction) - point).norm() < 1e-12);
    }
}

const std::vector<Vec3> kStarts{{1.0, 0.0, 1.0}, {2.0, 1.0, 1.0}, {3.0, 2.0, 1.0}, {1.5, 0.5, 1.0}};
const std::vector<double> kFractions{0.0, 0.1, 0.25, 0.5, 0.75, 0.9, 1.0};

} // namespace

TEST_CASE("REQ-029-03: sweepChart inverts a straight and an oblique extrusion",
          "[geom][sweep_chart]")
{
    for (const Vec3& vector : {Vec3(0.0, 0.0, 4.0), Vec3(1.0, -2.0, 3.0)}) {
        const SweepShape sweep = sweepOf({.vector = vector});
        for (const Vec3& start : kStarts) {
            for (const double f : kFractions) {
                checkRoundTrip(sweep, start, f);
            }
        }
    }
    // Downwards: the section is turned over, the fraction still from 0 at it.
    const SweepShape down = sweepOf({.vector = {0.0, 0.0, -2.0}});
    checkRoundTrip(down, {2.0, 1.0, 1.0}, 0.3);
}

TEST_CASE("REQ-029-03: sweepChart clamps within the tolerance and refuses beyond it",
          "[geom][sweep_chart]")
{
    const SweepShape sweep = sweepOf({.vector = {0.0, 0.0, 4.0}});
    // Just off the ends, within the tolerance: clamped.
    const auto below = sweepChart(sweep, {2.0, 1.0, 1.0 - 0.5 * kTol}, 0.5, kTol);
    REQUIRE(below);
    if (below) {
        CHECK(below->fraction == 0.0);
        CHECK((below->section - Vec3(2.0, 1.0, 1.0)).norm() < 1e-12);
    }
    const auto above = sweepChart(sweep, {2.0, 1.0, 5.0 + 0.5 * kTol}, 0.5, kTol);
    REQUIRE(above);
    if (above) {
        CHECK(above->fraction == 1.0);
    }
    // Beyond it: nothing.
    CHECK_FALSE(sweepChart(sweep, {2.0, 1.0, 1.0 - 1e-3}, 0.5, kTol));
    CHECK_FALSE(sweepChart(sweep, {2.0, 1.0, 5.1}, 0.5, kTol));

    // A quarter turn about the y axis (x = 0): the points of +x go to -z
    // (section turned over), and the arc ends in the plane x = 0, z < 0.
    const SweepShape quarter = sweepOf({.kind = SweepKind::Revolution,
                                        .axisPoint = {0.0, 0.0, 1.0},
                                        .axisDirection = Vec3::UnitY(),
                                        .angle = kPi / 2.0});
    // Half a turn: outside the quarter, on neither side.
    CHECK_FALSE(sweepChart(quarter, {-2.0, 1.0, 1.0}, 0.5, kTol));
    // Slightly before the start and after the end (an arc of 0.5 kTol at r = 2).
    const double tiny = 0.25 * kTol;
    const auto before =
        sweepChart(quarter, {2.0 * std::cos(tiny), 1.0, 1.0 + 2.0 * std::sin(tiny)}, 0.5, kTol);
    REQUIRE(before);
    if (before) {
        CHECK(before->fraction == 0.0);
        CHECK((before->section - Vec3(2.0, 1.0, 1.0)).norm() < 1e-12);
    }
    const auto after =
        sweepChart(quarter, {-2.0 * std::sin(tiny), 1.0, 1.0 - 2.0 * std::cos(tiny)}, 0.5, kTol);
    REQUIRE(after);
    if (after) {
        CHECK(after->fraction == 1.0);
    }
}

TEST_CASE("REQ-029-03: sweepChart inverts a partial revolution", "[geom][sweep_chart]")
{
    for (const Vec3& direction : {Vec3(Vec3::UnitY()), Vec3(-Vec3::UnitY())}) {
        for (const double angle : {kPi / 2.0, 1.0, 1.5 * kPi}) {
            const SweepShape sweep = sweepOf({.kind = SweepKind::Revolution,
                                              .axisPoint = {0.0, 0.0, 1.0},
                                              .axisDirection = direction,
                                              .angle = angle});
            REQUIRE_FALSE(sweep.fullTurn());
            for (const Vec3& start : kStarts) {
                for (const double f : kFractions) {
                    checkRoundTrip(sweep, start, f);
                }
            }
        }
    }
}

TEST_CASE("REQ-029-03: sweepChart of a full turn takes the seam by nearFraction",
          "[geom][sweep_chart]")
{
    const SweepShape whole = sweepOf({.kind = SweepKind::Revolution,
                                      .axisPoint = {0.0, 0.0, 1.0},
                                      .axisDirection = -Vec3::UnitY(),
                                      .angle = 2.0 * kPi});
    REQUIRE(whole.fullTurn());
    for (const Vec3& start : kStarts) {
        for (const double f : {0.1, 0.25, 0.5, 0.75, 0.9}) {
            checkRoundTrip(whole, start, f);
        }
    }
    // The seam (the section itself): 0 or 1, the nearer to nearFraction.
    const Vec3 seam{2.0, 1.0, 1.0};
    const auto low = sweepChart(whole, seam, 0.1, kTol);
    const auto high = sweepChart(whole, seam, 0.9, kTol);
    REQUIRE(low);
    REQUIRE(high);
    if (low && high) {
        CHECK(low->fraction == 0.0);
        CHECK(high->fraction == 1.0);
        CHECK((low->section - seam).norm() < 1e-12);
        CHECK((high->section - seam).norm() < 1e-12);
    }
    // Just past the seam either way: still by nearFraction, clamped.
    const Vec3 past = sweepPoint(whole, seam, 1e-9);
    const Vec3 short_ = sweepPoint(whole, seam, 1.0 - 1e-9);
    for (const Vec3& point : {past, short_}) {
        const auto a = sweepChart(whole, point, 0.2, kTol);
        const auto b = sweepChart(whole, point, 0.8, kTol);
        REQUIRE(a);
        REQUIRE(b);
        if (a && b) {
            CHECK(a->fraction == Approx(0.0).margin(1e-8));
            CHECK(b->fraction == Approx(1.0).margin(1e-8));
        }
    }
}

TEST_CASE("REQ-029-03: sweepChart of a point on the axis takes nearFraction", "[geom][sweep_chart]")
{
    const SweepShape quarter = sweepOf({.kind = SweepKind::Revolution,
                                        .axisPoint = {0.0, 0.0, 1.0},
                                        .axisDirection = Vec3::UnitY(),
                                        .angle = kPi / 2.0});
    const Vec3 onAxis{0.0, 1.5, 1.0};
    for (const double near : {0.0, 0.4, 1.0}) {
        const auto chart = sweepChart(quarter, onAxis, near, kTol);
        REQUIRE(chart);
        if (chart) {
            CHECK(chart->fraction == near);
            CHECK((chart->section - onAxis).norm() < 1e-12);
        }
    }
    const auto clamped = sweepChart(quarter, onAxis, 1.7, kTol);
    REQUIRE(clamped);
    if (clamped) {
        CHECK(clamped->fraction == 1.0);
    }
}
