// Feature 022, T04 (design §5.3; REQ-022-02, 06): the graded size field of
// a region.

#include "detail/size_field.hpp"

#include <fem/geom/drawing.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <numbers>
#include <random>
#include <span>
#include <vector>

namespace {

using fem::geom::CircleEntity;
using fem::geom::LineEntity;
using fem::geom::RegionEdge;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::Vec3;
using fem::mesher::detail::defaultRegionSize;
using fem::mesher::detail::regionSizeField;
using fem::mesher::detail::SizeField;
using fem::mesher::detail::SizeSample;

constexpr double kTol = 1e-9;

RegionEdge line(const Vec3& a, const Vec3& b)
{
    return {.shape = LineEntity{.start = a, .end = b}, .reversed = false};
}

// The rectangle [x0, x1] x [y0, y1], counterclockwise.
RegionLoop rectangle(double x0, double y0, double x1, double y1)
{
    const Vec3 a(x0, y0, 0);
    const Vec3 b(x1, y0, 0);
    const Vec3 c(x1, y1, 0);
    const Vec3 d(x0, y1, 0);
    return {line(a, b), line(b, c), line(c, d), line(d, a)};
}

// A hole: a circle walked clockwise.
RegionLoop hole(const Vec3& center, double radius)
{
    return {
        RegionEdge{.shape = CircleEntity{.center = center, .radius = radius}, .reversed = true}};
}

} // namespace

TEST_CASE("a size field without samples is uniform", "[mesher][size]")
{
    const SizeField field(2.0);
    CHECK(field.regionSize() == 2.0);
    CHECK(field.minSize() == 2.0);
    CHECK(field.at(Vec3(0, 0, 0)) == 2.0);
    CHECK(field.at(Vec3(1e6, -3, 7)) == 2.0);
}

TEST_CASE("a size field grows by the grade from its samples", "[mesher][size]")
{
    const SizeField field(1.0, {SizeSample{.point = Vec3(0, 0, 0), .size = 0.1}});
    CHECK(field.minSize() == 0.1);
    CHECK(std::abs(field.at(Vec3(0, 0, 0)) - 0.1) < 1e-12);
    CHECK(std::abs(field.at(Vec3(1, 0, 0)) - 0.4) < 1e-12);
    CHECK(field.at(Vec3(10, 0, 0)) == 1.0);
    // Samples not smaller than the region size count for nothing.
    const SizeField big(1.0, {SizeSample{.point = Vec3(0, 0, 0), .size = 5.0}});
    CHECK(big.at(Vec3(0, 0, 0)) == 1.0);

    // Scaled: every size twice.
    const SizeField twice = field.scaled(2.0);
    CHECK(twice.regionSize() == 2.0);
    CHECK(twice.minSize() == 0.2);
    CHECK(std::abs(twice.at(Vec3(1, 0, 0)) - 0.5) < 1e-12);
}

TEST_CASE("the default region size is a twentieth of the diagonal", "[mesher][size]")
{
    const RegionEntity region{.normal = Vec3::UnitZ(), .loops = {rectangle(0, 0, 30, 40)}};
    CHECK(std::abs(defaultRegionSize(region) - 2.5) < 1e-12);
}

TEST_CASE("the size is small near a small hole and grades away", "[mesher][size]")
{
    // REQ-022-06: a plate 100 x 100 with a hole of radius 1 in the middle.
    const RegionEntity region{.normal = Vec3::UnitZ(),
                              .loops = {rectangle(0, 0, 100, 100), hole(Vec3(50, 50, 0), 1.0)}};
    const SizeField field = regionSizeField(region, 10.0, {}, kTol);
    // On the hole: at most R pi / 8.
    const double limit = std::numbers::pi / 8.0;
    CHECK(field.at(Vec3(51, 50, 0)) <= limit + 1e-9);
    CHECK(field.at(Vec3(50, 49, 0)) <= limit + 1e-9);
    // Far from it: the region size, the corners not counted.
    CHECK(std::abs(field.at(Vec3(5, 5, 0)) - 10.0) < 1e-9);
    CHECK(std::abs(field.at(Vec3(0, 0, 0)) - 10.0) < 1e-9);

    // Lipschitz with the grade 0.3 (the ratio 1.3 between neighbours).
    std::mt19937 random(22);
    std::uniform_real_distribution<double> coordinate(0.0, 100.0);
    for (int k = 0; k < 2000; ++k) {
        const Vec3 x(coordinate(random), coordinate(random), 0);
        const Vec3 y(coordinate(random), coordinate(random), 0);
        CHECK(std::abs(field.at(x) - field.at(y)) <= 0.3 * (x - y).norm() + 1e-9);
    }
}

TEST_CASE("the size is half the width of a narrow strip", "[mesher][size]")
{
    // REQ-022-06: a strip 100 x 1; its ends do not count.
    const RegionEntity region{.normal = Vec3::UnitZ(), .loops = {rectangle(0, 0, 100, 1)}};
    const SizeField field = regionSizeField(region, 10.0, {}, kTol);
    CHECK(field.at(Vec3(50, 0, 0)) <= 0.5 + 1e-9);
    CHECK(field.at(Vec3(50, 1, 0)) <= 0.5 + 1e-9);
    CHECK(field.at(Vec3(20, 0.5, 0)) <= 0.5 + 0.3 * 0.5 + 1e-9);
    CHECK(field.minSize() >= 0.5 - 1e-9);
}

TEST_CASE("the size on a circle is at most an eighth of pi times its radius", "[mesher][size]")
{
    const RegionEntity region{
        .normal = Vec3::UnitZ(),
        .loops = {{RegionEdge{.shape = CircleEntity{.center = Vec3(0, 0, 0), .radius = 3.0},
                              .reversed = false}}}};
    const SizeField field = regionSizeField(region, 10.0, {}, kTol);
    const double limit = 3.0 * std::numbers::pi / 8.0;
    for (int k = 0; k < 16; ++k) {
        const double angle = 2.0 * std::numbers::pi * k / 16.0;
        CHECK(field.at(Vec3(3 * std::cos(angle), 3 * std::sin(angle), 0)) <= limit + 1e-9);
    }
}

TEST_CASE("a bar inside counts for the proximity both ways", "[mesher][size]")
{
    const RegionEntity region{.normal = Vec3::UnitZ(), .loops = {rectangle(0, 0, 10, 10)}};
    const std::vector<std::vector<Vec3>> inside{{Vec3(2, 5, 0), Vec3(8, 5, 0)}, {Vec3(5, 8, 0)}};
    const SizeField field = regionSizeField(region, 5.0, inside, kTol);
    // The border below the bar: 5 away.
    CHECK(field.at(Vec3(5, 0, 0)) <= 2.5 + 1e-9);
    // The bar: the border 5 away, the point 3 away (its samples, at most
    // 5/4 apart, need not fall at x = 5: plus the grade of half a step).
    CHECK(field.at(Vec3(5, 5, 0)) <= 1.5 + 0.3 * 5.0 / 8.0 + 0.05);
    // The point: the bar 3 away, the border 2.
    CHECK(field.at(Vec3(5, 8, 0)) <= 1.0 + 1e-9);
    // Without them, uniform away from the corners.
    const SizeField plain = regionSizeField(region, 5.0, {}, kTol);
    CHECK(std::abs(plain.at(Vec3(5, 0, 0)) - 5.0) < 1e-9);
}
