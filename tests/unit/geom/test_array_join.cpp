#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <stdexcept>
#include <vector>

// Feature 017 (design §5.6; REQ-017-24, 25): the placements of the arrays.

namespace {

using fem::geom::PolarArray;
using fem::geom::RectArray;
using fem::geom::Similarity;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;

void requireNear(const Vec3& a, const Vec3& b, double tol)
{
    INFO("(" << a.transpose() << ") vs (" << b.transpose() << ")");
    CHECK((a - b).norm() <= tol);
}

// Whether the placement maps x to y; also that it keeps the scale.
void requireMaps(const Similarity& s, const Vec3& x, const Vec3& y, double tol)
{
    CHECK(s.scale == 1.0);
    CHECK_FALSE(s.reflects());
    requireNear(s.apply(x), y, tol);
}

} // namespace

TEST_CASE("the rectangular array places the copies by columns, rows and levels", "[geom][array]")
{
    const double far = GENERATE(0.0, 1e6);
    const double tol = 1e-9 * (1.0 + far);
    const Vec3 x(far + 1.0, -far + 2.0, far + 3.0);
    const std::vector<Similarity> all = fem::geom::placements(
        RectArray{.columns = 3, .rows = 2, .levels = 2, .dx = 5.0, .dy = -4.0, .dz = 2.5});
    REQUIRE(all.size() == 12);
    requireMaps(all.front(), x, x, 0.0);
    std::size_t n = 0;
    for (int k = 0; k < 2; ++k) {
        for (int j = 0; j < 2; ++j) {
            for (int i = 0; i < 3; ++i) {
                INFO("column " << i << ", row " << j << ", level " << k);
                requireMaps(all[n++], x, x + Vec3(5.0 * i, -4.0 * j, 2.5 * k), tol);
            }
        }
    }
    // One level by default.
    CHECK(fem::geom::placements(RectArray{.columns = 4, .rows = 3, .dx = 1, .dy = 1}).size() == 12);
    CHECK(fem::geom::placements(RectArray{}).size() == 1);
    CHECK_THROWS_AS(fem::geom::placements(RectArray{.columns = 0}), std::invalid_argument);
    CHECK_THROWS_AS(fem::geom::placements(RectArray{.levels = -1}), std::invalid_argument);
}

TEST_CASE("the polar array turns the copies about the center", "[geom][array]")
{
    const double far = GENERATE(0.0, 1e6);
    const double tol = 1e-9 * (1.0 + far);
    const Vec3 center(far, far + 1.0, -far);
    // A point 10 to the right of the center, 2 above its plane.
    const Vec3 x = center + Vec3(10, 0, 2);
    const auto around = [&](double angle) {
        return Vec3(center + Vec3(10 * std::cos(angle), 10 * std::sin(angle), 2));
    };

    SECTION("a whole turn: 360 / n apart, either way")
    {
        const double sign = GENERATE(1.0, -1.0);
        const std::vector<Similarity> all = fem::geom::placements(
            PolarArray{.center = center, .items = 6, .fillRadians = sign * 2.0 * kPi}, x);
        REQUIRE(all.size() == 6);
        for (std::size_t k = 0; k < 6; ++k) {
            INFO("item " << k);
            requireMaps(all[k], x, around(sign * static_cast<double>(k) * kPi / 3.0), tol);
        }
    }
    SECTION("a part of a turn: the last at the angle")
    {
        const std::vector<Similarity> all = fem::geom::placements(
            PolarArray{.center = center, .items = 4, .fillRadians = -kPi / 2.0}, x);
        REQUIRE(all.size() == 4);
        for (std::size_t k = 0; k < 4; ++k) {
            INFO("item " << k);
            requireMaps(all[k], x, around(-static_cast<double>(k) * kPi / 6.0), tol);
        }
        // One item: only the original.
        CHECK(fem::geom::placements(PolarArray{.center = center, .items = 1, .fillRadians = 1.0}, x)
                  .size() == 1);
    }
    SECTION("without Rotate the copies only move, as the reference turns")
    {
        const Vec3 reference = center + Vec3(0, 10, 0);
        const std::vector<Similarity> all = fem::geom::placements(
            PolarArray{.center = center, .items = 4, .rotate = false}, reference);
        REQUIRE(all.size() == 4);
        for (std::size_t k = 0; k < 4; ++k) {
            INFO("item " << k);
            CHECK(all[k].q == Eigen::Matrix3d::Identity());
            const double angle = static_cast<double>(k) * kPi / 2.0;
            const Vec3 moved =
                center + Vec3(-10 * std::sin(angle), 10 * std::cos(angle), 0) - reference;
            requireMaps(all[k], reference, reference + moved, tol);
            // Another point moves the same way: no turn.
            requireMaps(all[k], x, x + moved, tol);
        }
    }
    SECTION("refusals")
    {
        CHECK_THROWS_AS(fem::geom::placements(PolarArray{.items = 0}, x), std::invalid_argument);
        CHECK_THROWS_AS(fem::geom::placements(PolarArray{.fillRadians = std::nan("")}, x),
                        std::invalid_argument);
    }
}
