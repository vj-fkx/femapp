#include <fem/geom/curve_algorithms.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

// Feature 015 (design §8): the algorithms on the curves, against exact
// values.

namespace {

using fem::geom::gradedFractions;
using fem::geom::Grading;

// The fractions of 009 as they were in the mesher (fractionsOf, design 009
// §5.5), kept here as the reference of the move.
std::vector<double> fractionsOf009(int n, double ratio, Grading grading)
{
    std::vector<double> lengths(static_cast<std::size_t>(n), 1.0);
    if (ratio != 1.0) {
        if (grading == Grading::TowardEnd && n > 1) {
            const double q = std::pow(ratio, 1.0 / (n - 1));
            for (int k = 1; k < n; ++k) {
                lengths[static_cast<std::size_t>(k)] = lengths[static_cast<std::size_t>(k - 1)] * q;
            }
        } else if (grading == Grading::TowardBoth) {
            const int m = (n + 1) / 2;
            if (m > 1) {
                const double q = std::pow(ratio, 1.0 / (m - 1));
                for (int k = 1; k < m; ++k) {
                    const double l = lengths[static_cast<std::size_t>(k - 1)] * q;
                    lengths[static_cast<std::size_t>(k)] = l;
                    lengths[static_cast<std::size_t>(n - 1 - k)] = l;
                }
            }
        }
    }
    double total = 0.0;
    for (const double l : lengths) {
        total += l;
    }
    std::vector<double> fractions{0.0};
    double sum = 0.0;
    for (int k = 0; k + 1 < n; ++k) {
        sum += lengths[static_cast<std::size_t>(k)];
        fractions.push_back(sum / total);
    }
    fractions.push_back(1.0);
    return fractions;
}

} // namespace

// T04: REQ-015-05 — the fractions are those of 009, bit for bit.
TEST_CASE("graded fractions are those of 009", "[geom][curve][division]")
{
    for (const Grading grading : {Grading::TowardEnd, Grading::TowardBoth}) {
        for (const double ratio : {1.0, 8.0, 3.0, 4.0, 0.37, 2.0, 0.1, 10.5, 1.0 + 1e-12}) {
            for (const int n : {1, 2, 3, 4, 5, 6, 7, 8, 11, 12, 50, 101}) {
                INFO("n " << n << ", ratio " << ratio << ", grading " << static_cast<int>(grading));
                CHECK(gradedFractions(n, ratio, grading) == fractionsOf009(n, ratio, grading));
            }
        }
    }
}

// T04: REQ-015-05 — the cases of 009 worked out by hand.
TEST_CASE("graded fractions of the cases of 009", "[geom][curve][division]")
{
    const auto close = [](double a, double b) { return std::abs(a - b) <= 1e-12; };
    // Toward the end: 1, 2, 4, 8 of 15.
    const auto end = gradedFractions(4, 8.0, Grading::TowardEnd);
    REQUIRE(end.size() == 5);
    CHECK(end.front() == 0.0);
    CHECK(close(end[1], 1.0 / 15.0));
    CHECK(close(end[2], 3.0 / 15.0));
    CHECK(close(end[3], 7.0 / 15.0));
    CHECK(end.back() == 1.0);
    // Toward both ends, odd: 1, 2, 4, 2, 1 of 10.
    const auto both = gradedFractions(5, 4.0, Grading::TowardBoth);
    REQUIRE(both.size() == 6);
    CHECK(close(both[1], 0.1));
    CHECK(close(both[2], 0.3));
    CHECK(close(both[3], 0.7));
    CHECK(close(both[4], 0.9));
    CHECK(both.back() == 1.0);
    // Uniform.
    CHECK(gradedFractions(1, 5.0, Grading::TowardEnd) == std::vector<double>{0.0, 1.0});
    const auto uniform = gradedFractions(4, 1.0, Grading::TowardBoth);
    CHECK(uniform == std::vector<double>{0.0, 0.25, 0.5, 0.75, 1.0});
}

// T04: REQ-015-05 (design §7) — no divisions, or a ratio that is not
// finite and positive, are refused.
TEST_CASE("graded fractions refuse invalid divisions", "[geom][curve][division]")
{
    CHECK_THROWS_AS(gradedFractions(0, 1.0, Grading::TowardEnd), std::invalid_argument);
    CHECK_THROWS_AS(gradedFractions(-3, 1.0, Grading::TowardEnd), std::invalid_argument);
    for (const double ratio : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::quiet_NaN()}) {
        CHECK_THROWS_AS(gradedFractions(3, ratio, Grading::TowardBoth), std::invalid_argument);
    }
}
