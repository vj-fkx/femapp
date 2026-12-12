#include "test_curves.hpp"

#include <fem/geom/curve_algorithms.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <stdexcept>
#include <utility>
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

namespace {

using fem::geom::Curve;
using fem::geom::Interval;
using fem::geom::length;
using fem::geom::LineCurve;
using fem::geom::parameterAtLength;
using fem::geom::PolylineCurve;
using fem::geom::Vec3;

bool relativelyClose(double value, double exact, double tolerance)
{
    return std::abs(value - exact) <= tolerance * std::abs(exact);
}

// The arc length of the parabola (t, t^2) from 0 to x.
double parabolaArc(double x)
{
    return 0.5 * x * std::sqrt(1.0 + 4.0 * x * x) + 0.25 * std::asinh(2.0 * x);
}

// REQ-015-02: the parameter at a length and back, from a, for a few lengths.
void checkRoundTrip(const Curve& curve, double a, double tolerance)
{
    const double total = length(curve, a, curve.domain().t1);
    for (const double f : {0.0, 0.1, 0.25, 0.5, 0.7, 0.9, 1.0}) {
        const double s = f * total;
        const double t = parameterAtLength(curve, a, s);
        INFO("fraction " << f << ", t " << t);
        CHECK(std::abs(length(curve, a, t) - s) <= tolerance * total);
    }
}

} // namespace

// T06: REQ-015-02 — the lines are exact.
TEST_CASE("the length of a line", "[geom][curve][length]")
{
    const LineCurve line(Vec3(1.0, -2.0, 0.5), Vec3(4.0, 2.0, 12.5), {.t0 = 2.0, .t1 = 5.0});
    const double full = 13.0; // 3, 4, 12
    CHECK(length(line) == full);
    CHECK(relativelyClose(length(line, 2.6, 4.1), full * 0.5, 1e-15));
    CHECK(relativelyClose(length(line, 4.1, 2.6), full * 0.5, 1e-15));
    // Clamped to the domain.
    CHECK(length(line, -10.0, 10.0) == full);
    CHECK(length(line, 3.0, 3.0) == 0.0);

    CHECK(parameterAtLength(line, 2.0, 0.0) == 2.0);
    CHECK(parameterAtLength(line, 2.0, full) == 5.0);
    CHECK(parameterAtLength(line, 2.0, 2.0 * full) == 5.0);
    CHECK(parameterAtLength(line, 3.5, -1.0) == 3.5);
    CHECK(relativelyClose(parameterAtLength(line, 2.0, full / 3.0), 3.0, 1e-15));
    CHECK(relativelyClose(parameterAtLength(line, 3.5, full / 6.0), 4.0, 1e-15));
    checkRoundTrip(line, 2.3, 1e-15);

    // A line of no length.
    const LineCurve point(Vec3(1.0, 1.0, 1.0), Vec3(1.0, 1.0, 1.0));
    CHECK(length(point) == 0.0);
    CHECK(parameterAtLength(point, 0.25, 1.0) == 0.25);
}

// T06: REQ-015-02 — a polyline is the sum of the distances of its pieces.
TEST_CASE("the length of a polyline", "[geom][curve][length]")
{
    // Pieces of 5, 1 (zero length in between) and 13.
    const std::vector<Vec3> vertices{Vec3(0.0, 0.0, 0.0), Vec3(3.0, 4.0, 0.0), Vec3(3.0, 4.0, 0.0),
                                     Vec3(3.0, 4.0, 1.0), Vec3(6.0, 8.0, 13.0)};
    const PolylineCurve open(vertices, false);
    CHECK(length(open) == 19.0);
    CHECK(relativelyClose(length(open, 0.5, 3.5), 2.5 + 1.0 + 6.5, 1e-15));
    CHECK(relativelyClose(length(open, 1.0, 3.0), 1.0, 1e-15));
    // The vertices at their lengths; where a piece has no length, the
    // smallest parameter.
    CHECK(parameterAtLength(open, 0.0, 5.0) == 1.0);
    CHECK(parameterAtLength(open, 0.0, 6.0) == 3.0);
    CHECK(relativelyClose(parameterAtLength(open, 0.0, 2.5), 0.5, 1e-15));
    CHECK(relativelyClose(parameterAtLength(open, 0.5, 4.0), 3.0 + 0.5 / 13.0, 1e-15));
    CHECK(parameterAtLength(open, 0.0, 100.0) == 4.0);
    checkRoundTrip(open, 0.0, 1e-15);
    checkRoundTrip(open, 1.7, 1e-15);

    // Closed: the last piece back to the first vertex.
    const PolylineCurve square(
        {Vec3(0.0, 0.0, 0.0), Vec3(2.0, 0.0, 0.0), Vec3(2.0, 2.0, 0.0), Vec3(0.0, 2.0, 0.0)}, true);
    CHECK(length(square) == 8.0);
    CHECK(relativelyClose(length(square, 3.5, 4.0), 1.0, 1e-15));
    CHECK(relativelyClose(parameterAtLength(square, 1.0, 5.0), 3.5, 1e-15));

    // A piece keeps the parameters and the lengths of the original.
    const auto piece = open.piece(0.5, 3.5);
    CHECK(relativelyClose(length(*piece), 10.0, 1e-15));
    CHECK(relativelyClose(length(*piece, 1.0, 3.5), length(open, 1.0, 3.5), 1e-15));
    CHECK(relativelyClose(parameterAtLength(*piece, 0.5, 4.0), parameterAtLength(open, 0.5, 4.0),
                          1e-15));
}

// T06: REQ-015-02, NFR-015-03 — the general path against the exact lengths.
TEST_CASE("the length of the test curves", "[geom][curve][length]")
{
    using fem::geom::test::Circle;
    using fem::geom::test::Gerono;
    using fem::geom::test::Helix;
    using fem::geom::test::Parabola;
    constexpr double kPi = std::numbers::pi;

    SECTION("circle")
    {
        const Circle circle(Vec3(3.0, -1.0, 2.0), 2.5);
        CHECK(relativelyClose(length(circle), 2.0 * kPi * 2.5, 1e-10));
        CHECK(relativelyClose(length(circle, 0.3, 2.1), 2.5 * 1.8, 1e-10));
        const auto piece = circle.piece(1.0, 5.0);
        CHECK(relativelyClose(length(*piece), 2.5 * 4.0, 1e-10));
        CHECK(relativelyClose(length(*piece, 0.0, 2.0), 2.5 * 1.0, 1e-10));
        // The parameter at a length is a + s / r.
        CHECK(std::abs(parameterAtLength(circle, 0.5, 2.5 * 3.0) - 3.5) <= 1e-10);
        CHECK(std::abs(parameterAtLength(*piece, 2.0, 2.5 * 2.5) - 4.5) <= 1e-10);
        checkRoundTrip(circle, 0.0, 1e-10);
        checkRoundTrip(*piece, 1.5, 1e-10);
    }
    SECTION("helix")
    {
        const double r = 1.5;
        const double c = 0.4;
        const Helix helix(r, c, {.t0 = -kPi, .t1 = 3.0 * kPi});
        const double perTurn = 2.0 * kPi * std::sqrt(r * r + c * c);
        CHECK(relativelyClose(length(helix), 2.0 * perTurn, 1e-10));
        CHECK(relativelyClose(length(helix, 0.0, 2.0 * kPi), perTurn, 1e-10));
        const auto piece = helix.piece(0.2, 1.3);
        CHECK(relativelyClose(length(*piece), 1.1 * std::sqrt(r * r + c * c), 1e-10));
        checkRoundTrip(helix, -kPi, 1e-10);
        checkRoundTrip(*piece, 0.4, 1e-10);
    }
    SECTION("parabola")
    {
        const Parabola parabola({.t0 = -1.0, .t1 = 2.0});
        CHECK(relativelyClose(length(parabola), parabolaArc(2.0) - parabolaArc(-1.0), 1e-10));
        CHECK(relativelyClose(length(parabola, -0.5, 1.5), parabolaArc(1.5) - parabolaArc(-0.5),
                              1e-10));
        const auto piece = parabola.piece(0.25, 1.75);
        CHECK(relativelyClose(length(*piece), parabolaArc(1.75) - parabolaArc(0.25), 1e-10));
        // The t at the length to x = 1 from x = 0 is 1.
        CHECK(std::abs(parameterAtLength(parabola, 0.0, parabolaArc(1.0)) - 1.0) <= 1e-10);
        checkRoundTrip(parabola, -1.0, 1e-10);
        checkRoundTrip(*piece, 0.25, 1e-10);
    }
    SECTION("lemniscate")
    {
        // No closed form: the symmetry halves it, and it crosses itself.
        const Gerono gerono;
        const double total = length(gerono);
        CHECK(relativelyClose(length(gerono, 0.0, kPi), 0.5 * total, 1e-10));
        CHECK(relativelyClose(length(gerono, 0.0, 0.5 * kPi), 0.25 * total, 1e-10));
        checkRoundTrip(gerono, 0.0, 1e-10);
        checkRoundTrip(gerono, 1.0, 1e-10);
    }
}

namespace {

using fem::geom::tessellate;

// REQ-015-06: the parameters go from t0 to t1 in order, and the curve at 64
// points of each step stays within `sag` of its chord.
void checkSag(const Curve& curve, double sag)
{
    const std::vector<double> t = tessellate(curve, sag);
    REQUIRE(t.size() >= 2);
    CHECK(t.front() == curve.domain().t0);
    CHECK(t.back() == curve.domain().t1);
    double worst = 0.0;
    for (std::size_t k = 0; k + 1 < t.size(); ++k) {
        REQUIRE(t[k] < t[k + 1]);
        const Vec3 a = curve.point(t[k]);
        const Vec3 b = curve.point(t[k + 1]);
        const Vec3 ab = b - a;
        for (int j = 1; j < 64; ++j) {
            const Vec3 p = curve.point(t[k] + (t[k + 1] - t[k]) * j / 64.0);
            const double u = std::clamp((p - a).dot(ab) / ab.squaredNorm(), 0.0, 1.0);
            worst = std::max(worst, (p - (a + u * ab)).norm());
        }
    }
    INFO("sag " << sag << ", " << t.size() << " points, worst " << worst);
    CHECK(worst <= sag);
}

} // namespace

// T07: REQ-015-06 — a line gives its two ends, a polyline its vertices.
TEST_CASE("the polygonal approximation of the lines", "[geom][curve][tessellation]")
{
    const LineCurve line(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 2.0, 3.0), {.t0 = 2.0, .t1 = 5.0});
    CHECK(tessellate(line, 1e-6) == std::vector<double>{2.0, 5.0});
    const PolylineCurve open({Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), Vec3(1.0, 1.0, 0.0)},
                             false);
    CHECK(tessellate(open, 1e-6) == std::vector<double>{0.0, 1.0, 2.0});
    const PolylineCurve closed({Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), Vec3(1.0, 1.0, 0.0)},
                               true);
    CHECK(tessellate(closed, 1e-6) == std::vector<double>{0.0, 1.0, 2.0, 3.0});
    const auto piece = open.piece(0.5, 1.5);
    CHECK(tessellate(*piece, 1e-6) == std::vector<double>{0.5, 1.0, 1.5});
}

// T07: REQ-015-06, NFR-015-03 — the sag holds on the test curves.
TEST_CASE("the polygonal approximation of the test curves", "[geom][curve][tessellation]")
{
    using fem::geom::test::Circle;
    using fem::geom::test::Gerono;
    using fem::geom::test::Helix;
    constexpr double kPi = std::numbers::pi;

    const Circle circle(Vec3(1.0, 2.0, 3.0), 2.0);
    const Helix helix(1.5, 0.4, {.t0 = -kPi, .t1 = 3.0 * kPi});
    const Gerono gerono;
    const auto arc = circle.piece(0.3, 2.0);
    for (const double sag : {1e-2, 1e-4, 1e-6}) {
        checkSag(circle, sag);
        checkSag(helix, sag);
        checkSag(gerono, sag);
        checkSag(*arc, sag);
    }
    // A coarse sag still follows the turn of the tangent: at most 10 degrees
    // a step, so at least 36 steps around the circle.
    CHECK(tessellate(circle, 10.0).size() >= 37);
}

// T07: REQ-015-06 (design §7) — a sag that is not finite and positive.
TEST_CASE("the polygonal approximation refuses an invalid sag", "[geom][curve][tessellation]")
{
    const LineCurve line(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0));
    for (const double sag : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                             std::numeric_limits<double>::quiet_NaN()}) {
        CHECK_THROWS_AS(tessellate(line, sag), std::invalid_argument);
    }
}

namespace {

using fem::geom::closestPoint;
using fem::geom::CurveProjection;

// REQ-015-15: where the test scene goes, far from the origin and scaled.
struct Placement
{
    Vec3 offset = Vec3::Zero();
    double scale = 1.0;

    [[nodiscard]] Vec3 map(const Vec3& x) const { return offset + scale * x; }
};

std::vector<Placement> placements()
{
    const Vec3 far(1e6, -1e6, 1e6);
    return {{},
            {.offset = far, .scale = 1.0},
            {.offset = far, .scale = 1e3},
            {.offset = far, .scale = 1e-3}};
}

// The tolerance of a drawing whose box has this diagonal (Drawing::tolerance).
double toleranceOf(double diagonal)
{
    return 1e-9 * std::max(1.0, diagonal);
}

// The projection of p (in the frame of the scene) on the curve, against the
// point and the distance expected in that frame.
void checkClosest(const Curve& curve, const Placement& place, const Vec3& p, const Vec3& expected,
                  double tolerance)
{
    const Vec3 q = place.map(p);
    const CurveProjection found = closestPoint(curve, q, tolerance);
    const Vec3 exact = place.map(expected);
    INFO("p " << p.transpose() << ", t " << found.t << ", point " << found.point.transpose());
    CHECK((found.point - exact).norm() <= tolerance);
    CHECK(std::abs(found.distance - (q - exact).norm()) <= tolerance);
    CHECK((curve.point(found.t) - found.point).norm() <= tolerance);
}

} // namespace

// T08: REQ-015-03, 15 — the lines: the projection, clamped to the ends.
TEST_CASE("the closest point of the lines", "[geom][curve][closest]")
{
    {
        const Placement place = GENERATE(from_range(placements()));
        INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
        const double tolerance = toleranceOf(place.scale * 10.0);
        const LineCurve line(place.map(Vec3(0.0, 0.0, 0.0)), place.map(Vec3(4.0, 0.0, 0.0)),
                             {.t0 = 1.0, .t1 = 3.0});
        checkClosest(line, place, Vec3(1.0, 2.0, 0.0), Vec3(1.0, 0.0, 0.0), tolerance);
        checkClosest(line, place, Vec3(-3.0, 1.0, 1.0), Vec3(0.0, 0.0, 0.0), tolerance);
        checkClosest(line, place, Vec3(7.0, -1.0, 0.0), Vec3(4.0, 0.0, 0.0), tolerance);
        CHECK(closestPoint(line, place.map(Vec3(-3.0, 1.0, 1.0)), tolerance).t == 1.0);
        CHECK(closestPoint(line, place.map(Vec3(7.0, -1.0, 0.0)), tolerance).t == 3.0);

        // An L: the vertex, and a tie between the two pieces that gives the
        // smaller t.
        const PolylineCurve corner({place.map(Vec3(0.0, 0.0, 0.0)), place.map(Vec3(2.0, 0.0, 0.0)),
                                    place.map(Vec3(2.0, 2.0, 0.0))},
                                   false);
        checkClosest(corner, place, Vec3(3.0, -1.0, 0.0), Vec3(2.0, 0.0, 0.0), tolerance);
        CHECK(closestPoint(corner, place.map(Vec3(3.0, -1.0, 0.0)), tolerance).t == 1.0);
        checkClosest(corner, place, Vec3(1.0, 1.0, 0.0), Vec3(1.0, 0.0, 0.0), tolerance);
        // The parameter, as precise as the tolerance along a piece.
        CHECK(std::abs(closestPoint(corner, place.map(Vec3(1.0, 1.0, 0.0)), tolerance).t - 0.5) <=
              tolerance / place.scale);
        checkClosest(corner, place, Vec3(2.5, 1.5, 0.0), Vec3(2.0, 1.5, 0.0), tolerance);
    }
}

// T08: REQ-015-03, 15, NFR-015-03 — the general path on the test curves.
TEST_CASE("the closest point of the test curves", "[geom][curve][closest]")
{
    using fem::geom::test::Circle;
    using fem::geom::test::Helix;
    using fem::geom::test::Moved;
    using fem::geom::test::Parabola;
    constexpr double kPi = std::numbers::pi;

    {
        const Placement place = GENERATE(from_range(placements()));
        INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
        const auto moved = [&](std::shared_ptr<const Curve> inner) {
            return Moved(std::move(inner), place.offset, place.scale);
        };
        const double tolerance = toleranceOf(place.scale * 20.0);

        SECTION("circle")
        {
            const Vec3 c(1.0, -2.0, 0.5);
            const double r = 2.0;
            const Moved circle = moved(std::make_shared<Circle>(c, r));
            const auto at = [&](double t, double rho, double h) -> Vec3 {
                return c + Vec3(rho * std::cos(t), rho * std::sin(t), h);
            };
            // Far enough from t = 0 that the end is no tie at the scale 1e-3, where
            // the tolerance is 1e-6 of the circle.
            for (const double theta : {0.0, 0.7, 2.0, kPi, 4.4, 2.0 * kPi - 0.1}) {
                INFO("theta " << theta);
                // Inside, outside, above and on the circle.
                checkClosest(circle, place, at(theta, 0.5, 0.0), at(theta, r, 0.0), tolerance);
                checkClosest(circle, place, at(theta, 3.5, 0.0), at(theta, r, 0.0), tolerance);
                checkClosest(circle, place, at(theta, 1.2, 0.8), at(theta, r, 0.0), tolerance);
                checkClosest(circle, place, at(theta, r, 0.0), at(theta, r, 0.0), tolerance);
            }
            // The centre is at the same distance from every point: t = 0.
            const CurveProjection centre = closestPoint(circle, place.map(c), tolerance);
            CHECK(centre.t == 0.0);
            CHECK(std::abs(centre.distance - place.scale * r) <= tolerance);
            // On an arc, the nearest end.
            const auto arc = circle.piece(0.5, 2.0);
            checkClosest(*arc, place, at(3.0, 1.0, 0.0), at(2.0, r, 0.0), tolerance);
            checkClosest(*arc, place, at(1.1, 1.0, 0.3), at(1.1, r, 0.0), tolerance);
        }
        SECTION("helix")
        {
            const double r = 1.5;
            const double c = 0.4;
            const Moved helix =
                moved(std::make_shared<Helix>(r, c, Interval{.t0 = -kPi, .t1 = 3.0 * kPi}));
            const auto on = [&](double t, double rho) {
                return Vec3(rho * std::cos(t), rho * std::sin(t), c * t);
            };
            for (const double theta : {-2.0, 0.3, 1.9, 4.0, 7.5}) {
                INFO("theta " << theta);
                checkClosest(helix, place, on(theta, 2.5), on(theta, r), tolerance);
                checkClosest(helix, place, on(theta, 0.7), on(theta, r), tolerance);
                checkClosest(helix, place, on(theta, r), on(theta, r), tolerance);
            }
            // On the axis, the point of the helix at the same height.
            checkClosest(helix, place, Vec3(0.0, 0.0, c * 2.2), on(2.2, r), tolerance);
            // Beyond the ends.
            checkClosest(helix, place, Vec3(0.0, 0.0, -5.0), on(-kPi, r), tolerance);
        }
        SECTION("parabola")
        {
            const Moved parabola =
                moved(std::make_shared<Parabola>(Interval{.t0 = -2.0, .t1 = 2.5}));
            // (0, 1) is at the same distance from t = -1/sqrt(2) and
            // t = 1/sqrt(2): the smaller t.
            const double t = 0.5 * std::numbers::sqrt2;
            checkClosest(parabola, place, Vec3(0.0, 1.0, 0.0), Vec3(-t, t * t, 0.0), tolerance);
            // Below the vertex, the vertex; a point on the normal at t = 1.
            checkClosest(parabola, place, Vec3(0.0, -1.0, 0.3), Vec3(0.0, 0.0, 0.0), tolerance);
            checkClosest(parabola, place, Vec3(1.0, 1.0, 0.0) + 0.3 * Vec3(-2.0, 1.0, 0.0),
                         Vec3(1.0, 1.0, 0.0), tolerance);
            // Beyond the end, along its tangent.
            checkClosest(parabola, place, Vec3(3.5, 11.25, 0.0), Vec3(2.5, 6.25, 0.0), tolerance);
        }
    }
}

namespace {

using fem::geom::CurveIntersection;
using fem::geom::intersect;

// A line of the scene, placed.
LineCurve placedLine(const Placement& place, const Vec3& a, const Vec3& b, Interval domain = {})
{
    return {place.map(a), place.map(b), domain};
}

PolylineCurve placedPolyline(const Placement& place, std::vector<Vec3> vertices, bool closed)
{
    for (Vec3& v : vertices) {
        v = place.map(v);
    }
    return {std::move(vertices), closed};
}

// One crossing, against its parameters and its point in the frame of the
// scene; parameters as precise as the tolerance along a unit of length.
void checkCrossing(const CurveIntersection& found, std::size_t k, const Placement& place,
                   double first, double second, const Vec3& point, double tolerance)
{
    REQUIRE(found.crossings.size() > k);
    const auto& c = found.crossings[k];
    INFO("crossing " << k << ": " << c.first << ", " << c.second << ", " << c.point.transpose());
    CHECK(std::abs(c.first - first) <= tolerance / place.scale);
    CHECK(std::abs(c.second - second) <= tolerance / place.scale);
    CHECK((c.point - place.map(point)).norm() <= tolerance);
}

} // namespace

// T09: REQ-015-04, 15 — two lines, as the contacts of 009.
TEST_CASE("the intersection of two lines", "[geom][curve][intersection]")
{
    {
        const Placement place = GENERATE(from_range(placements()));
        INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
        const double tolerance = toleranceOf(place.scale * 10.0);
        const LineCurve base = placedLine(place, Vec3(0.0, 0.0, 0.0), Vec3(4.0, 0.0, 0.0));

        SECTION("crossing")
        {
            const auto found = intersect(
                base, placedLine(place, Vec3(1.0, -1.0, 0.0), Vec3(1.0, 3.0, 0.0)), tolerance);
            CHECK(found.crossings.size() == 1);
            CHECK(found.overlaps.empty());
            checkCrossing(found, 0, place, 0.25, 0.25, Vec3(1.0, 0.0, 0.0), tolerance);
            CHECK_FALSE(found.crossings[0].firstAtEnd);
            CHECK_FALSE(found.crossings[0].secondAtEnd);
        }
        SECTION("crossing in 3D, with the domains of the lines")
        {
            const LineCurve first =
                placedLine(place, Vec3(0.0, 0.0, 0.0), Vec3(2.0, 2.0, 2.0), {.t0 = 2.0, .t1 = 4.0});
            const LineCurve second = placedLine(place, Vec3(0.0, 2.0, 1.0), Vec3(2.0, 0.0, 1.0),
                                                {.t0 = -1.0, .t1 = 1.0});
            const auto found = intersect(first, second, tolerance);
            CHECK(found.crossings.size() == 1);
            checkCrossing(found, 0, place, 3.0, 0.0, Vec3(1.0, 1.0, 1.0), tolerance);
        }
        SECTION("T")
        {
            const auto found = intersect(
                base, placedLine(place, Vec3(2.0, 0.0, 0.0), Vec3(2.0, 3.0, 0.0)), tolerance);
            CHECK(found.crossings.size() == 1);
            checkCrossing(found, 0, place, 0.5, 0.0, Vec3(2.0, 0.0, 0.0), tolerance);
            CHECK_FALSE(found.crossings[0].firstAtEnd);
            CHECK(found.crossings[0].secondAtEnd);
            // The other way round.
            const auto reversed = intersect(
                placedLine(place, Vec3(2.0, 3.0, 0.0), Vec3(2.0, 0.0, 0.0)), base, tolerance);
            checkCrossing(reversed, 0, place, 1.0, 0.5, Vec3(2.0, 0.0, 0.0), tolerance);
            CHECK(reversed.crossings[0].firstAtEnd);
            CHECK_FALSE(reversed.crossings[0].secondAtEnd);
        }
        SECTION("ends")
        {
            const auto found = intersect(
                base, placedLine(place, Vec3(4.0, 0.0, 0.0), Vec3(4.0, 3.0, 0.0)), tolerance);
            CHECK(found.crossings.size() == 1);
            checkCrossing(found, 0, place, 1.0, 0.0, Vec3(4.0, 0.0, 0.0), tolerance);
            CHECK(found.crossings[0].firstAtEnd);
            CHECK(found.crossings[0].secondAtEnd);
            // End to end in line.
            const auto inLine = intersect(
                base, placedLine(place, Vec3(6.0, 0.0, 0.0), Vec3(4.0, 0.0, 0.0)), tolerance);
            CHECK(inLine.overlaps.empty());
            CHECK(inLine.crossings.size() == 1);
            checkCrossing(inLine, 0, place, 1.0, 1.0, Vec3(4.0, 0.0, 0.0), tolerance);
        }
        SECTION("parallel, and skew in 3D")
        {
            CHECK(intersect(base, placedLine(place, Vec3(0.0, 1.0, 0.0), Vec3(4.0, 1.0, 0.0)),
                            tolerance)
                      .crossings.empty());
            const auto skew = intersect(
                base, placedLine(place, Vec3(1.0, -1.0, 1.0), Vec3(1.0, 1.0, 1.0)), tolerance);
            CHECK(skew.crossings.empty());
            CHECK(skew.overlaps.empty());
        }
        SECTION("collinear, overlapping the other way")
        {
            const auto found = intersect(
                base, placedLine(place, Vec3(6.0, 0.0, 0.0), Vec3(2.0, 0.0, 0.0)), tolerance);
            CHECK(found.crossings.empty());
            REQUIRE(found.overlaps.size() == 1);
            const auto& o = found.overlaps[0];
            CHECK(std::abs(o.first.t0 - 0.5) <= tolerance / place.scale);
            CHECK(std::abs(o.first.t1 - 1.0) <= tolerance / place.scale);
            CHECK(std::abs(o.second.t0 - 0.5) <= tolerance / place.scale);
            CHECK(std::abs(o.second.t1 - 1.0) <= tolerance / place.scale);
        }
        SECTION("a line of no length on another")
        {
            const auto found = intersect(
                placedLine(place, Vec3(1.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)), base, tolerance);
            CHECK(found.crossings.size() == 1);
            checkCrossing(found, 0, place, 0.0, 0.25, Vec3(1.0, 0.0, 0.0), tolerance);
        }
    }
}

// T15a: REQ-015-04, NFR-015-02 — intersectLines gives what intersect gives,
// bit for bit, on random pairs that cross, touch at their ends, make a T,
// overlap, miss each other or are shorter than the tolerance.
TEST_CASE("intersectLines is intersect for two lines", "[geom][curve][intersection]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const double tolerance = toleranceOf(place.scale * 10.0);
    std::mt19937 random(7);
    std::uniform_real_distribution<double> coordinate(0.0, 4.0);
    std::uniform_real_distribution<double> fraction(0.0, 1.0);
    std::uniform_int_distribution<int> kind(0, 5);
    const auto pointIn = [&] { return Vec3(coordinate(random), coordinate(random), 0.0); };
    for (int k = 0; k < 2000; ++k) {
        const Vec3 a = pointIn();
        const Vec3 b = pointIn();
        Vec3 c = pointIn();
        Vec3 d = pointIn();
        switch (kind(random)) {
        case 0: // an end on an end
            c = b;
            break;
        case 1: // an end on the interior: a T
            c = a + fraction(random) * (b - a);
            break;
        case 2: // on the same line: an overlap or ends that touch
            c = a + (fraction(random) * 1.5 - 0.25) * (b - a);
            d = a + (fraction(random) * 1.5 - 0.25) * (b - a);
            break;
        case 3: // shorter than the tolerance
            d = c + Vec3(0.1, 0.0, 0.0) * tolerance / place.scale;
            break;
        default: // anywhere: a crossing or nothing
            break;
        }
        const Interval domain{.t0 = fraction(random), .t1 = 1.0 + fraction(random)};
        const LineCurve first = placedLine(place, a, b, domain);
        const LineCurve second = placedLine(place, c, d);
        const CurveIntersection general = intersect(first, second, tolerance);
        const auto lines = fem::geom::intersectLines(first, second, tolerance);
        INFO("pair " << k);
        REQUIRE(general.crossings.size() == (lines.crossing ? 1U : 0U));
        REQUIRE(general.overlaps.size() == (lines.overlap ? 1U : 0U));
        if (lines.crossing) {
            const auto& g = general.crossings.front();
            const auto& l = *lines.crossing;
            CHECK(g.first == l.first);
            CHECK(g.second == l.second);
            CHECK(g.point == l.point);
            CHECK(g.firstAtEnd == l.firstAtEnd);
            CHECK(g.secondAtEnd == l.secondAtEnd);
        }
        if (lines.overlap) {
            const auto& g = general.overlaps.front();
            const auto& l = *lines.overlap;
            CHECK(g.first.t0 == l.first.t0);
            CHECK(g.first.t1 == l.first.t1);
            CHECK(g.second.t0 == l.second.t0);
            CHECK(g.second.t1 == l.second.t1);
        }
    }
}

// T09: REQ-015-04, 15 — a polyline piece by piece, in its parameters.
TEST_CASE("the intersection of polylines", "[geom][curve][intersection]")
{
    {
        const Placement place = GENERATE(from_range(placements()));
        INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
        const double tolerance = toleranceOf(place.scale * 10.0);
        // An L from (0, 0) to (2, 0) to (2, 2).
        const PolylineCurve corner = placedPolyline(
            place, {Vec3(0.0, 0.0, 0.0), Vec3(2.0, 0.0, 0.0), Vec3(2.0, 2.0, 0.0)}, false);

        SECTION("a line through a vertex: one point")
        {
            const auto found = intersect(
                corner, placedLine(place, Vec3(3.0, -1.0, 0.0), Vec3(1.0, 1.0, 0.0)), tolerance);
            CHECK(found.crossings.size() == 1);
            checkCrossing(found, 0, place, 1.0, 0.5, Vec3(2.0, 0.0, 0.0), tolerance);
            CHECK_FALSE(found.crossings[0].firstAtEnd);
        }
        SECTION("a line across both pieces")
        {
            const auto found = intersect(
                corner, placedLine(place, Vec3(0.0, -1.0, 0.0), Vec3(3.0, 2.0, 0.0)), tolerance);
            REQUIRE(found.crossings.size() == 2);
            checkCrossing(found, 0, place, 0.5, 1.0 / 3.0, Vec3(1.0, 0.0, 0.0), tolerance);
            checkCrossing(found, 1, place, 1.5, 2.0 / 3.0, Vec3(2.0, 1.0, 0.0), tolerance);
        }
        SECTION("an overlap across a vertex is one stretch")
        {
            const PolylineCurve straight = placedPolyline(
                place, {Vec3(0.0, 0.0, 0.0), Vec3(2.0, 0.0, 0.0), Vec3(4.0, 0.0, 0.0)}, false);
            const auto found = intersect(
                straight, placedLine(place, Vec3(1.0, 0.0, 0.0), Vec3(3.0, 0.0, 0.0)), tolerance);
            CHECK(found.crossings.empty());
            REQUIRE(found.overlaps.size() == 1);
            const auto& o = found.overlaps[0];
            CHECK(std::abs(o.first.t0 - 0.5) <= tolerance / place.scale);
            CHECK(std::abs(o.first.t1 - 1.5) <= tolerance / place.scale);
            CHECK(std::abs(o.second.t0) <= tolerance / place.scale);
            CHECK(std::abs(o.second.t1 - 1.0) <= tolerance / place.scale);
        }
        SECTION("two polylines, a closed one and a piece")
        {
            // A closed rectangle that the L crosses twice.
            const PolylineCurve square = placedPolyline(place,
                                                        {Vec3(1.5, -1.0, 0.0), Vec3(3.0, -1.0, 0.0),
                                                         Vec3(3.0, 1.0, 0.0), Vec3(1.5, 1.0, 0.0)},
                                                        true);
            const auto found = intersect(corner, square, tolerance);
            // (1.5, 0) on the last side, back to the first vertex; (2, 1) on
            // the third, from (3, 1) to (1.5, 1).
            REQUIRE(found.crossings.size() == 2);
            checkCrossing(found, 0, place, 0.75, 3.5, Vec3(1.5, 0.0, 0.0), tolerance);
            checkCrossing(found, 1, place, 1.5, 2.0 + 1.0 / 1.5, Vec3(2.0, 1.0, 0.0), tolerance);
            // A piece of the L keeps the parameters.
            const auto piece = corner.piece(0.25, 1.75);
            const auto onPiece = intersect(*piece, square, tolerance);
            REQUIRE(onPiece.crossings.size() == 2);
            checkCrossing(onPiece, 0, place, 0.75, 3.5, Vec3(1.5, 0.0, 0.0), tolerance);
            checkCrossing(onPiece, 1, place, 1.5, 2.0 + 1.0 / 1.5, Vec3(2.0, 1.0, 0.0), tolerance);
        }
    }
}

namespace {

using fem::geom::selfIntersections;

void checkOverlap(const CurveIntersection& found, std::size_t k, const Placement& place,
                  Interval first, Interval second, double tolerance)
{
    REQUIRE(found.overlaps.size() > k);
    const auto& o = found.overlaps[k];
    INFO("overlap " << k << ": [" << o.first.t0 << ", " << o.first.t1 << "], [" << o.second.t0
                    << ", " << o.second.t1 << "]");
    // The ends of an overlap are found by halving where the curves part,
    // which they do slowly: as precise as the tolerance along a unit of
    // length, to a factor.
    const double slack = 10.0 * tolerance / place.scale;
    CHECK(std::abs(o.first.t0 - first.t0) <= slack);
    CHECK(std::abs(o.first.t1 - first.t1) <= slack);
    CHECK(std::abs(o.second.t0 - second.t0) <= slack);
    CHECK(std::abs(o.second.t1 - second.t1) <= slack);
}

} // namespace

// T10: REQ-015-04, 15, NFR-015-03 — the general path: a line and a circle,
// two circles.
TEST_CASE("the intersection of the test curves", "[geom][curve][intersection]")
{
    using fem::geom::test::Circle;
    using fem::geom::test::Moved;
    constexpr double kPi = std::numbers::pi;

    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const double tolerance = toleranceOf(place.scale * 10.0);
    const auto moved = [&](std::shared_ptr<const Curve> inner) {
        return Moved(std::move(inner), place.offset, place.scale);
    };
    // The unit circle around the origin.
    const Moved circle = moved(std::make_shared<Circle>(Vec3::Zero(), 1.0));

    SECTION("a line across the circle")
    {
        const LineCurve line = placedLine(place, Vec3(-2.0, 0.5, 0.0), Vec3(2.0, 0.5, 0.0));
        const double x = std::sqrt(0.75);
        const auto found = intersect(line, circle, tolerance);
        CHECK(found.overlaps.empty());
        REQUIRE(found.crossings.size() == 2);
        checkCrossing(found, 0, place, (2.0 - x) / 4.0, 5.0 * kPi / 6.0, Vec3(-x, 0.5, 0.0),
                      tolerance);
        checkCrossing(found, 1, place, (2.0 + x) / 4.0, kPi / 6.0, Vec3(x, 0.5, 0.0), tolerance);
        // The other way round, by the parameter on the circle.
        const auto reversed = intersect(circle, line, tolerance);
        REQUIRE(reversed.crossings.size() == 2);
        checkCrossing(reversed, 0, place, kPi / 6.0, (2.0 + x) / 4.0, Vec3(x, 0.5, 0.0), tolerance);
    }
    SECTION("a line tangent to the circle, and one that misses it")
    {
        const auto tangent = intersect(placedLine(place, Vec3(-2.0, 1.0, 0.0), Vec3(2.0, 1.0, 0.0)),
                                       circle, tolerance);
        REQUIRE(tangent.crossings.size() == 1);
        CHECK((tangent.crossings[0].point - place.map(Vec3(0.0, 1.0, 0.0))).norm() <=
              std::sqrt(tolerance * place.scale));
        CHECK(intersect(placedLine(place, Vec3(-2.0, 1.5, 0.0), Vec3(2.0, 1.5, 0.0)), circle,
                        tolerance)
                  .crossings.empty());
        // Above the plane of the circle.
        CHECK(intersect(placedLine(place, Vec3(-2.0, 0.0, 0.1), Vec3(2.0, 0.0, 0.1)), circle,
                        tolerance)
                  .crossings.empty());
    }
    SECTION("a line that grazes the circle crosses it twice")
    {
        // 1e-3 inside the circle: the two crossings are 0.09 rad apart, often
        // within one step of the approximation, where the chords cannot tell
        // them apart (found by the CI of 016 on macOS).
        constexpr double kInside = 1e-3;
        const double half = std::sqrt(1.0 - (1.0 - kInside) * (1.0 - kInside));
        for (const double angle : {0.3, 1.0, 1.7, 2.2, 3.5, 4.0, 5.1, 6.0}) {
            INFO("angle " << angle);
            const Vec3 u(std::cos(angle), std::sin(angle), 0.0);
            const Vec3 v(-std::sin(angle), std::cos(angle), 0.0);
            const Vec3 foot = (1.0 - kInside) * u;
            const auto found = intersect(
                placedLine(place, Vec3(foot - 2.0 * v), Vec3(foot + 2.0 * v)), circle, tolerance);
            CHECK(found.overlaps.empty());
            REQUIRE(found.crossings.size() == 2);
            CHECK((found.crossings[0].point - place.map(Vec3(foot - half * v))).norm() <=
                  10.0 * tolerance);
            CHECK((found.crossings[1].point - place.map(Vec3(foot + half * v))).norm() <=
                  10.0 * tolerance);
        }
    }
    SECTION("two circles in two points")
    {
        const Moved other = moved(std::make_shared<Circle>(Vec3(1.0, 0.0, 0.0), 1.0));
        const double y = std::sqrt(0.75);
        const auto found = intersect(circle, other, tolerance);
        CHECK(found.overlaps.empty());
        REQUIRE(found.crossings.size() == 2);
        checkCrossing(found, 0, place, kPi / 3.0, 2.0 * kPi / 3.0, Vec3(0.5, y, 0.0), tolerance);
        checkCrossing(found, 1, place, 5.0 * kPi / 3.0, 4.0 * kPi / 3.0, Vec3(0.5, -y, 0.0),
                      tolerance);
        CHECK_FALSE(found.crossings[0].firstAtEnd);
    }
    SECTION("two tangent circles")
    {
        const Moved other = moved(std::make_shared<Circle>(Vec3(2.0, 0.0, 0.0), 1.0));
        const auto found = intersect(circle, other, tolerance);
        REQUIRE(found.crossings.size() == 1);
        CHECK((found.crossings[0].point - place.map(Vec3(1.0, 0.0, 0.0))).norm() <=
              std::sqrt(tolerance * place.scale));
    }
    SECTION("a circle and an arc of it, and the circle twice")
    {
        const auto arc = circle.piece(0.3, 2.0);
        const auto found = intersect(circle, *arc, tolerance);
        CHECK(found.crossings.empty());
        REQUIRE(found.overlaps.size() == 1);
        checkOverlap(found, 0, place, {.t0 = 0.3, .t1 = 2.0}, {.t0 = 0.3, .t1 = 2.0}, tolerance);
        const auto reversed = intersect(*arc, circle, tolerance);
        CHECK(reversed.crossings.empty());
        REQUIRE(reversed.overlaps.size() == 1);
        checkOverlap(reversed, 0, place, {.t0 = 0.3, .t1 = 2.0}, {.t0 = 0.3, .t1 = 2.0}, tolerance);

        const Moved same = moved(std::make_shared<Circle>(Vec3::Zero(), 1.0));
        const auto twice = intersect(circle, same, tolerance);
        CHECK(twice.crossings.empty());
        REQUIRE(twice.overlaps.size() == 1);
        checkOverlap(twice, 0, place, {.t0 = 0.0, .t1 = 2.0 * kPi}, {.t0 = 0.0, .t1 = 2.0 * kPi},
                     tolerance);
    }
}

// T10: REQ-015-04, 15, NFR-015-03 — where a curve meets itself.
TEST_CASE("the self-intersections", "[geom][curve][intersection]")
{
    using fem::geom::test::Circle;
    using fem::geom::test::Gerono;
    using fem::geom::test::Moved;
    constexpr double kPi = std::numbers::pi;

    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const double tolerance = toleranceOf(place.scale * 10.0);

    SECTION("the lemniscate crosses itself at the origin")
    {
        const Moved gerono(std::make_shared<Gerono>(), place.offset, place.scale);
        const auto found = selfIntersections(gerono, tolerance);
        CHECK(found.overlaps.empty());
        REQUIRE(found.crossings.size() == 1);
        checkCrossing(found, 0, place, kPi / 2.0, 3.0 * kPi / 2.0, Vec3::Zero(), tolerance);
        // A circle does not, even across its closing point.
        const Moved circle(std::make_shared<Circle>(Vec3::Zero(), 1.0), place.offset, place.scale);
        CHECK(selfIntersections(circle, tolerance).crossings.empty());
    }
    SECTION("a polyline in a loop")
    {
        const PolylineCurve loop =
            placedPolyline(place,
                           {Vec3(0.0, 0.0, 0.0), Vec3(2.0, 0.0, 0.0), Vec3(2.0, 2.0, 0.0),
                            Vec3(1.0, 2.0, 0.0), Vec3(1.0, -1.0, 0.0)},
                           false);
        const auto found = selfIntersections(loop, tolerance);
        CHECK(found.overlaps.empty());
        REQUIRE(found.crossings.size() == 1);
        checkCrossing(found, 0, place, 0.5, 3.0 + 2.0 / 3.0, Vec3(1.0, 0.0, 0.0), tolerance);
        // A closed square only meets itself at its vertices.
        const PolylineCurve square = placedPolyline(
            place,
            {Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), Vec3(1.0, 1.0, 0.0), Vec3(0.0, 1.0, 0.0)},
            true);
        CHECK(selfIntersections(square, tolerance).crossings.empty());
        CHECK(selfIntersections(placedLine(place, Vec3::Zero(), Vec3(1.0, 1.0, 1.0)), tolerance)
                  .crossings.empty());
    }
}

namespace {

using fem::geom::divide;

// REQ-015-05: the parameters of the division of [a, b]: the ends exact, and
// each part the fraction asked of the length, within `tolerance`.
void checkDivision(const Curve& curve, double a, double b, const std::vector<double>& fractions,
                   double tolerance)
{
    const std::vector<double> t = divide(curve, a, b, fractions);
    REQUIRE(t.size() == fractions.size());
    CHECK(t.front() == a);
    CHECK(t.back() == b);
    const double total = length(curve, a, b);
    for (std::size_t k = 0; k + 1 < t.size(); ++k) {
        INFO("part " << k << ", from " << t[k] << " to " << t[k + 1]);
        CHECK(t[k] <= t[k + 1]);
        const double part = length(curve, t[k], t[k + 1]) / total;
        CHECK(std::abs(part - (fractions[k + 1] - fractions[k])) <= tolerance);
    }
}

// The divisions of the tests: uniform, toward the end and symmetric.
std::vector<std::vector<double>> divisions()
{
    return {
        gradedFractions(7, 1.0, Grading::TowardEnd),  gradedFractions(6, 5.0, Grading::TowardEnd),
        gradedFractions(5, 0.2, Grading::TowardEnd),  gradedFractions(7, 3.0, Grading::TowardBoth),
        gradedFractions(8, 4.0, Grading::TowardBoth), gradedFractions(1, 1.0, Grading::TowardEnd)};
}

} // namespace

// T11: REQ-015-05 — on a line the fraction is the parameter, ends exact.
TEST_CASE("the division of a line", "[geom][curve][division]")
{
    const LineCurve line(Vec3(1.0, 2.0, 3.0), Vec3(-4.0, 0.5, 7.0), {.t0 = -2.0, .t1 = 3.0});
    for (const std::vector<double>& fractions : divisions()) {
        for (const auto& [a, b] : {std::pair{-2.0, 3.0}, std::pair{-1.3, 0.7}}) {
            const std::vector<double> t = divide(line, a, b, fractions);
            REQUIRE(t.size() == fractions.size());
            CHECK(t.front() == a);
            CHECK(t.back() == b);
            for (std::size_t k = 1; k + 1 < t.size(); ++k) {
                CHECK(t[k] == a + fractions[k] * (b - a));
            }
            checkDivision(line, a, b, fractions, 1e-12);
        }
    }
    // The ends clamped to the domain and put in order, as in length.
    const std::vector<double> half{0.0, 0.5, 1.0};
    CHECK(divide(line, 3.0, -2.0, half) == std::vector<double>{-2.0, 0.5, 3.0});
    CHECK(divide(line, -5.0, 9.0, half) == std::vector<double>{-2.0, 0.5, 3.0});
    // A stretch of length zero.
    CHECK(divide(line, 1.0, 1.0, half) == std::vector<double>{1.0, 1.0, 1.0});
}

// T11: REQ-015-05 — a polyline by its length, across the vertices.
TEST_CASE("the division of a polyline", "[geom][curve][division]")
{
    const PolylineCurve open(
        {Vec3(0.0, 0.0, 0.0), Vec3(3.0, 0.0, 0.0), Vec3(3.0, 1.0, 0.0), Vec3(-2.0, 1.0, 4.0)},
        false);
    const PolylineCurve closed({Vec3(0.0, 0.0, 0.0), Vec3(2.0, 0.0, 0.0), Vec3(2.0, 5.0, 0.0)},
                               true);
    for (const std::vector<double>& fractions : divisions()) {
        checkDivision(open, 0.0, 3.0, fractions, 1e-12);
        checkDivision(open, 0.4, 2.5, fractions, 1e-12);
        checkDivision(closed, 0.0, 3.0, fractions, 1e-12);
    }
    // A square in quarters: each fraction falls on a vertex.
    const PolylineCurve square(
        {Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), Vec3(1.0, 1.0, 0.0), Vec3(0.0, 1.0, 0.0)}, true);
    const std::vector<double> quarters = gradedFractions(4, 1.0, Grading::TowardEnd);
    const std::vector<double> t = divide(square, 0.0, 4.0, quarters);
    REQUIRE(t.size() == 5);
    for (std::size_t k = 0; k < t.size(); ++k) {
        CHECK(std::abs(t[k] - static_cast<double>(k)) <= 1e-12);
    }
}

// T11: REQ-015-05, NFR-015-03 — the general path: the circle, whose length
// is r times the angle, and the helix, also far from the origin and scaled.
TEST_CASE("the division of the test curves", "[geom][curve][division]")
{
    using fem::geom::test::Circle;
    using fem::geom::test::Helix;
    using fem::geom::test::Moved;
    using fem::geom::test::Parabola;
    constexpr double kPi = std::numbers::pi;

    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const auto moved = [&](std::shared_ptr<const Curve> inner) {
        return Moved(std::move(inner), place.offset, place.scale);
    };
    const Moved circle = moved(std::make_shared<Circle>(Vec3(3.0, -1.0, 2.0), 2.5));
    const Moved helix =
        moved(std::make_shared<Helix>(1.5, 0.4, Interval{.t0 = -kPi, .t1 = 3.0 * kPi}));
    const Moved parabola = moved(std::make_shared<Parabola>(Interval{.t0 = -1.0, .t1 = 2.0}));
    for (const std::vector<double>& fractions : divisions()) {
        checkDivision(circle, 0.0, 2.0 * kPi, fractions, 1e-10);
        checkDivision(circle, 0.3, 5.0, fractions, 1e-10);
        checkDivision(helix, -kPi, 3.0 * kPi, fractions, 1e-10);
        checkDivision(parabola, -1.0, 2.0, fractions, 1e-10);
        // On the circle the parameters are those of the fractions.
        const std::vector<double> t = divide(circle, 0.3, 5.0, fractions);
        for (std::size_t k = 0; k < t.size(); ++k) {
            CHECK(std::abs(t[k] - (0.3 + fractions[k] * 4.7)) <= 1e-10);
        }
    }
}

// ---- Feature 016, T09 (design §5.3; REQ-016-05, NFR-016-03): the exact
// intersections of the arcs ----

namespace {

using fem::geom::ArcCurve;
using fem::geom::CurveKind;

constexpr double kPi = std::numbers::pi;

// An arc of the scene, placed.
ArcCurve placedArc(const Placement& place, const Vec3& center, double radius, const Vec3& normal,
                   double start, double sweep)
{
    return {place.map(center), place.scale * radius, normal, start, sweep};
}

// The same curve through the general paths of the 015.
fem::geom::test::Moved general(const ArcCurve& arc)
{
    return {std::make_shared<ArcCurve>(arc), Vec3::Zero(), 1.0};
}

} // namespace

TEST_CASE("the intersection of a line and an arc", "[geom][curve][intersection][arc]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const double tolerance = toleranceOf(place.scale * 10.0);
    const ArcCurve circle = placedArc(place, Vec3::Zero(), 1.0, Vec3::UnitZ(), 0.0, 2.0 * kPi);
    const ArcCurve quarter = placedArc(place, Vec3::Zero(), 1.0, Vec3::UnitZ(), 0.0, kPi / 2);
    const double h = std::sqrt(0.75);

    SECTION("in the plane, two points")
    {
        const auto found =
            intersect(placedLine(place, Vec3(-2, 0.5, 0), Vec3(2, 0.5, 0)), circle, tolerance);
        REQUIRE(found.crossings.size() == 2);
        CHECK(found.overlaps.empty());
        checkCrossing(found, 0, place, (2.0 - h) / 4.0, 5.0 * kPi / 6.0, Vec3(-h, 0.5, 0),
                      tolerance);
        checkCrossing(found, 1, place, (2.0 + h) / 4.0, kPi / 6.0, Vec3(h, 0.5, 0), tolerance);
        CHECK_FALSE(found.crossings[0].firstAtEnd);
        CHECK_FALSE(found.crossings[0].secondAtEnd);
    }
    SECTION("the arc first: the parameters swap")
    {
        const auto found =
            intersect(circle, placedLine(place, Vec3(-2, 0.5, 0), Vec3(2, 0.5, 0)), tolerance);
        REQUIRE(found.crossings.size() == 2);
        checkCrossing(found, 0, place, kPi / 6.0, (2.0 + h) / 4.0, Vec3(h, 0.5, 0), tolerance);
        checkCrossing(found, 1, place, 5.0 * kPi / 6.0, (2.0 - h) / 4.0, Vec3(-h, 0.5, 0),
                      tolerance);
    }
    SECTION("tangent, and tangent within the tolerance: one point")
    {
        for (const double gap : {0.0, 0.5, -0.5}) {
            const double y = 1.0 + gap * tolerance / place.scale;
            const auto found =
                intersect(placedLine(place, Vec3(-2, y, 0), Vec3(2, y, 0)), circle, tolerance);
            INFO("gap " << gap);
            REQUIRE(found.crossings.size() == 1);
            CHECK(std::abs(found.crossings[0].second - kPi / 2) <= 1e-6);
            CHECK((found.crossings[0].point - place.map(Vec3(0, 1, 0))).norm() <= tolerance);
        }
        const double y = 1.0 + 3.0 * tolerance / place.scale;
        CHECK(intersect(placedLine(place, Vec3(-2, y, 0), Vec3(2, y, 0)), circle, tolerance)
                  .crossings.empty());
    }
    SECTION("across the plane")
    {
        const auto found =
            intersect(placedLine(place, Vec3(0, 1, -1), Vec3(0, 1, 3)), quarter, tolerance);
        REQUIRE(found.crossings.size() == 1);
        checkCrossing(found, 0, place, 0.25, kPi / 2, Vec3(0, 1, 0), tolerance);
        CHECK(found.crossings[0].secondAtEnd);
        CHECK(intersect(placedLine(place, Vec3(0, 0.9, -1), Vec3(0, 0.9, 1)), quarter, tolerance)
                  .crossings.empty());
        CHECK(intersect(placedLine(place, Vec3(0, 1, 0.5), Vec3(0, 1, 3)), quarter, tolerance)
                  .crossings.empty());
    }
    SECTION("outside the angle of the arc, and past its end within the tolerance")
    {
        CHECK(intersect(placedLine(place, Vec3(-2, -0.5, 0), Vec3(2, -0.5, 0)), quarter, tolerance)
                  .crossings.empty());
        // Through the circle just before the start of the quarter.
        const double angle = -0.5 * tolerance / place.scale;
        const Vec3 p(std::cos(angle), std::sin(angle), 0.0);
        const auto found =
            intersect(placedLine(place, p - Vec3(1, 1, 0), p + Vec3(1, 1, 0)), quarter, tolerance);
        REQUIRE(found.crossings.size() == 1);
        CHECK(found.crossings[0].second == 0.0);
        CHECK(found.crossings[0].secondAtEnd);
        CHECK_FALSE(found.crossings[0].firstAtEnd);
    }
    SECTION("a polyline around a circle touches it four times")
    {
        const auto found = intersect(
            placedPolyline(place, {Vec3(-1, -1, 0), Vec3(1, -1, 0), Vec3(1, 1, 0), Vec3(-1, 1, 0)},
                           true),
            circle, tolerance);
        REQUIRE(found.crossings.size() == 4);
        checkCrossing(found, 0, place, 0.5, 3.0 * kPi / 2, Vec3(0, -1, 0), tolerance);
        checkCrossing(found, 1, place, 1.5, 0.0, Vec3(1, 0, 0), tolerance);
        checkCrossing(found, 2, place, 2.5, kPi / 2, Vec3(0, 1, 0), tolerance);
        checkCrossing(found, 3, place, 3.5, kPi, Vec3(-1, 0, 0), tolerance);
    }
    CHECK(selfIntersections(circle, tolerance).crossings.empty());
}

TEST_CASE("the intersection of two arcs", "[geom][curve][intersection][arc]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const double tolerance = toleranceOf(place.scale * 10.0);
    const Vec3 z = Vec3::UnitZ();
    const ArcCurve circle = placedArc(place, Vec3::Zero(), 1.0, z, 0.0, 2.0 * kPi);
    const double h = std::sqrt(0.75);

    SECTION("in one plane, two points")
    {
        const auto found =
            intersect(circle, placedArc(place, Vec3(1, 0, 0), 1.0, z, 0.0, 2.0 * kPi), tolerance);
        REQUIRE(found.crossings.size() == 2);
        checkCrossing(found, 0, place, kPi / 3, 2.0 * kPi / 3, Vec3(0.5, h, 0), tolerance);
        checkCrossing(found, 1, place, 5.0 * kPi / 3, 4.0 * kPi / 3, Vec3(0.5, -h, 0), tolerance);
    }
    SECTION("tangent outside and inside: one point")
    {
        const auto outside =
            intersect(circle, placedArc(place, Vec3(2, 0, 0), 1.0, z, 0.0, 2.0 * kPi), tolerance);
        REQUIRE(outside.crossings.size() == 1);
        checkCrossing(outside, 0, place, 0.0, kPi, Vec3(1, 0, 0), tolerance);
        const auto inside =
            intersect(placedArc(place, Vec3::Zero(), 2.0, z, 0.0, 2.0 * kPi),
                      placedArc(place, Vec3(1, 0, 0), 1.0, z, 0.0, 2.0 * kPi), tolerance);
        REQUIRE(inside.crossings.size() == 1);
        checkCrossing(inside, 0, place, 0.0, 0.0, Vec3(2, 0, 0), tolerance);
    }
    SECTION("concentric of other radii, apart, and in parallel planes: nothing")
    {
        CHECK(intersect(circle, placedArc(place, Vec3::Zero(), 0.5, z, 0.0, 2.0 * kPi), tolerance)
                  .crossings.empty());
        CHECK(intersect(circle, placedArc(place, Vec3(3, 0, 0), 1.0, z, 0.0, 2.0 * kPi), tolerance)
                  .crossings.empty());
        CHECK(intersect(circle, placedArc(place, Vec3(0, 0, 1), 1.0, z, 0.0, 2.0 * kPi), tolerance)
                  .crossings.empty());
    }
    SECTION("on one circle: the shared stretch")
    {
        const auto found =
            intersect(placedArc(place, Vec3::Zero(), 1.0, z, 0.0, kPi),
                      placedArc(place, Vec3::Zero(), 1.0, z, kPi / 2, kPi), tolerance);
        CHECK(found.crossings.empty());
        REQUIRE(found.overlaps.size() == 1);
        checkOverlap(found, 0, place, {.t0 = kPi / 2, .t1 = kPi}, {.t0 = kPi / 2, .t1 = kPi},
                     tolerance);
    }
    SECTION("on one circle the other way round")
    {
        // About -Z, the angle theta is pi - theta about +Z.
        const auto found =
            intersect(placedArc(place, Vec3::Zero(), 1.0, z, 0.0, 3.0 * kPi / 4),
                      placedArc(place, Vec3::Zero(), 1.0, -z, 0.0, kPi / 2), tolerance);
        REQUIRE(found.overlaps.size() == 1);
        checkOverlap(found, 0, place, {.t0 = kPi / 2, .t1 = 3.0 * kPi / 4},
                     {.t0 = kPi / 4, .t1 = kPi / 2}, tolerance);
    }
    SECTION("on one circle across the seam of the first")
    {
        const auto found = intersect(
            circle, placedArc(place, Vec3::Zero(), 1.0, z, 3.0 * kPi / 2, kPi), tolerance);
        REQUIRE(found.overlaps.size() == 2);
        checkOverlap(found, 0, place, {.t0 = 0.0, .t1 = kPi / 2},
                     {.t0 = 2.0 * kPi, .t1 = 5.0 * kPi / 2}, tolerance);
        checkOverlap(found, 1, place, {.t0 = 3.0 * kPi / 2, .t1 = 2.0 * kPi},
                     {.t0 = 3.0 * kPi / 2, .t1 = 2.0 * kPi}, tolerance);
    }
    SECTION("on one circle across the seam of the second")
    {
        // The seam of the circle about -Z is at the angle pi about +Z.
        const auto found =
            intersect(placedArc(place, Vec3::Zero(), 1.0, z, 3.0 * kPi / 4, kPi / 2),
                      placedArc(place, Vec3::Zero(), 1.0, -z, 0.0, 2.0 * kPi), tolerance);
        REQUIRE(found.overlaps.size() == 2);
        checkOverlap(found, 0, place, {.t0 = 3.0 * kPi / 4, .t1 = kPi}, {.t0 = 0.0, .t1 = kPi / 4},
                     tolerance);
        checkOverlap(found, 1, place, {.t0 = kPi, .t1 = 5.0 * kPi / 4},
                     {.t0 = 7.0 * kPi / 4, .t1 = 2.0 * kPi}, tolerance);
    }
    SECTION("on one circle end to end: a point")
    {
        const auto found =
            intersect(placedArc(place, Vec3::Zero(), 1.0, z, 0.0, kPi / 2),
                      placedArc(place, Vec3::Zero(), 1.0, z, kPi / 2, kPi / 2), tolerance);
        CHECK(found.overlaps.empty());
        REQUIRE(found.crossings.size() == 1);
        checkCrossing(found, 0, place, kPi / 2, kPi / 2, Vec3(0, 1, 0), tolerance);
        CHECK(found.crossings[0].firstAtEnd);
        CHECK(found.crossings[0].secondAtEnd);
    }
    SECTION("in planes that cross")
    {
        const auto found = intersect(
            circle,
            placedArc(place, Vec3(0, 0, 0.5), std::sqrt(1.25), Vec3::UnitY(), 0.0, 2.0 * kPi),
            tolerance);
        REQUIRE(found.crossings.size() == 2);
        CHECK(std::abs(found.crossings[0].first) <= 1e-9);
        CHECK(std::abs(found.crossings[1].first - kPi) <= 1e-9);
        CHECK((found.crossings[0].point - place.map(Vec3(1, 0, 0))).norm() <= tolerance);
        CHECK((found.crossings[1].point - place.map(Vec3(-1, 0, 0))).norm() <= tolerance);
    }
    SECTION("in planes that cross, touching at one point")
    {
        const auto found = intersect(
            circle, placedArc(place, Vec3(2, 0, 0), 1.0, Vec3::UnitY(), 0.0, 2.0 * kPi), tolerance);
        REQUIRE(found.crossings.size() == 1);
        CHECK((found.crossings[0].point - place.map(Vec3(1, 0, 0))).norm() <= tolerance);
    }
}

namespace {

// The exact path against the general one on a pair: the same points, to the
// convergence of the general path. Counts the pairs that differ.
void compare(const Curve& a, const Curve& b, const Curve& generalA, const Curve& generalB,
             double tolerance, int& pairs, int& differ, int& crossings)
{
    const auto exact = intersect(a, b, tolerance);
    const auto other = intersect(generalA, generalB, tolerance);
    ++pairs;
    crossings += static_cast<int>(exact.crossings.size());
    bool same = exact.crossings.size() == other.crossings.size() &&
                exact.overlaps.size() == other.overlaps.size();
    for (std::size_t k = 0; same && k < exact.crossings.size(); ++k) {
        same = (exact.crossings[k].point - other.crossings[k].point).norm() <= 1e3 * tolerance &&
               exact.crossings[k].firstAtEnd == other.crossings[k].firstAtEnd &&
               exact.crossings[k].secondAtEnd == other.crossings[k].secondAtEnd;
    }
    if (!same) {
        ++differ;
        UNSCOPED_INFO("pair " << pairs << ": " << exact.crossings.size() << " exact, "
                              << other.crossings.size() << " general");
    }
}

// A random unit vector.
Vec3 randomDirection(std::mt19937& random)
{
    std::normal_distribution<double> normal;
    const Vec3 v(normal(random), normal(random), normal(random));
    return v.normalized();
}

} // namespace

TEST_CASE("the exact intersections of the arcs agree with the general path",
          "[geom][curve][intersection][arc]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const double tolerance = toleranceOf(place.scale * 10.0);
    std::mt19937 random(2016);
    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    std::uniform_real_distribution<double> radius(0.3, 1.5);
    std::uniform_real_distribution<double> angle(-kPi, kPi);
    std::uniform_real_distribution<double> sweep(0.2, 2.0 * kPi);
    const auto randomArc = [&](const Vec3& normal) {
        const Vec3 center(unit(random), unit(random), 0.0);
        return placedArc(
            place,
            std::abs(normal.z()) == 1.0 ? center : Vec3(unit(random), unit(random), unit(random)),
            radius(random), normal, angle(random), sweep(random));
    };
    // A point of the circle of an arc, in the scene.
    const auto onCircle = [&](const ArcCurve& arc) {
        const double t = angle(random);
        const auto& f = arc.frame();
        return Vec3((arc.center() - place.offset) / place.scale +
                    arc.radius() / place.scale * (std::cos(t) * f.x + std::sin(t) * f.y));
    };
    int pairs = 0;
    int differ = 0;
    int crossings = 0;

    SECTION("a line and an arc in one plane")
    {
        for (int k = 0; k < 2000; ++k) {
            const ArcCurve arc = randomArc(Vec3::UnitZ());
            const LineCurve line = placedLine(place, Vec3(2 * unit(random), 2 * unit(random), 0),
                                              Vec3(2 * unit(random), 2 * unit(random), 0));
            compare(line, arc, line, general(arc), tolerance, pairs, differ, crossings);
        }
    }
    SECTION("a line across the plane of an arc")
    {
        for (int k = 0; k < 2000; ++k) {
            const ArcCurve arc = randomArc(randomDirection(random));
            // Half of them through a point of the circle.
            const Vec3 through = k % 2 == 0 ? onCircle(arc) : Vec3(unit(random), unit(random), 0);
            const Vec3 d = randomDirection(random);
            const double s = 0.5 + 0.4 * unit(random);
            const LineCurve line =
                placedLine(place, through - 2.0 * s * d, through + 2.0 * (1 - s) * d);
            compare(line, arc, line, general(arc), tolerance, pairs, differ, crossings);
        }
    }
    SECTION("two arcs in one plane")
    {
        for (int k = 0; k < 2000; ++k) {
            const ArcCurve a = randomArc(Vec3::UnitZ());
            const ArcCurve b = randomArc(k % 2 == 0 ? Vec3(Vec3::UnitZ()) : Vec3(-Vec3::UnitZ()));
            compare(a, b, general(a), general(b), tolerance, pairs, differ, crossings);
        }
    }
    SECTION("two arcs in planes that cross")
    {
        for (int k = 0; k < 2000; ++k) {
            const ArcCurve a = randomArc(randomDirection(random));
            // b through a point of a's circle (half of them), in another plane.
            const Vec3 nb = randomDirection(random);
            const Vec3 u = nb.cross(randomDirection(random)).normalized();
            const double r = radius(random);
            const Vec3 p =
                k % 2 == 0 ? onCircle(a) : Vec3(unit(random), unit(random), unit(random));
            const ArcCurve b = placedArc(place, p - r * u, r, nb, angle(random), sweep(random));
            compare(a, b, general(a), general(b), tolerance, pairs, differ, crossings);
        }
    }
    INFO(pairs << " pairs, " << crossings << " crossings");
    CHECK(differ == 0);            // first, so that it reports the pairs
    CHECK(crossings > pairs / 10); // a sanity floor: most random pairs do not meet
}
