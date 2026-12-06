#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <numbers>
#include <random>

// Feature 016, T14 (design §5.1, §5.4; REQ-016-06, 07, 08): the circle and
// arc constructions against the expected geometry, with the direction and
// the normal of each case, and each refusal.

namespace {

using fem::geom::ArcEntity;
using fem::geom::arcSweep;
using fem::geom::CircleEntity;
using fem::geom::ConstructionError;
using fem::geom::planeFrame;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr double kTol = 1e-9;
constexpr double kRelative = 1e-12;

// The point of the arc at `angle`.
Vec3 pointAt(const ArcEntity& arc, double angle)
{
    const auto frame = planeFrame(arc.normal);
    return arc.center + arc.radius * (std::cos(angle) * frame.x + std::sin(angle) * frame.y);
}

Vec3 startOf(const ArcEntity& arc)
{
    return pointAt(arc, arc.startAngle);
}

Vec3 endOf(const ArcEntity& arc)
{
    return pointAt(arc, arc.endAngle);
}

double sweepOf(const ArcEntity& arc)
{
    return arcSweep(arc.startAngle, arc.endAngle);
}

// The unit tangent of the arc, counterclockwise, at `angle`.
Vec3 tangentAt(const ArcEntity& arc, double angle)
{
    const auto frame = planeFrame(arc.normal);
    return -std::sin(angle) * frame.x + std::cos(angle) * frame.y;
}

// Whether `p` is within the relative error of `q`, at the scale `scale`.
bool near(const Vec3& p, const Vec3& q, double scale = 1.0)
{
    return (p - q).norm() <= kRelative * scale;
}

bool near(double a, double b, double scale = 1.0)
{
    return std::abs(a - b) <= kRelative * scale;
}

// Whether `angle` falls inside the arc.
bool inside(const ArcEntity& arc, double angle)
{
    return arcSweep(arc.startAngle, angle) < sweepOf(arc);
}

Vec3 randomPoint(std::mt19937& random, double size)
{
    std::uniform_real_distribution<double> d(-size, size);
    return {d(random), d(random), d(random)};
}

} // namespace

TEST_CASE("circleCenterRadius keeps the center and the radius, the normal made unit",
          "[geom][construction]")
{
    const Vec3 c{1.0, -2.0, 3.0};
    const auto circle = fem::geom::circleCenterRadius(c, 2.5, Vec3(0.0, 0.0, 4.0), kTol);
    REQUIRE(circle.has_value());
    CHECK(circle->center == c);
    CHECK(circle->radius == 2.5);
    CHECK(circle->normal == Vec3::UnitZ());

    const auto tilted = fem::geom::circleCenterRadius(c, 1.0, Vec3(1.0, 1.0, 0.0), kTol);
    REQUIRE(tilted.has_value());
    CHECK(near(tilted->normal, Vec3(1.0, 1.0, 0.0).normalized()));
}

TEST_CASE("circleCenterRadius refuses a radius at or below the tolerance", "[geom][construction]")
{
    const double r = GENERATE(0.0, -1.0, kTol, std::nan(""), HUGE_VAL);
    const auto circle = fem::geom::circleCenterRadius(Vec3::Zero(), r, Vec3::UnitZ(), kTol);
    REQUIRE_FALSE(circle.has_value());
    CHECK(circle.error() == ConstructionError::ZeroLength);
    CHECK(fem::geom::circleCenterRadius(Vec3::Zero(), 1.0, Vec3::Zero(), kTol).error() ==
          ConstructionError::ZeroLength);
}

TEST_CASE("circleTwoPoints is the circle of the diameter, in the plane of the first point",
          "[geom][construction]")
{
    const auto circle = fem::geom::circleTwoPoints({1.0, 2.0, 3.0}, {4.0, 6.0, 9.0}, kTol);
    REQUIRE(circle.has_value());
    CHECK(near(circle->center, Vec3(2.5, 4.0, 3.0)));
    CHECK(near(circle->radius, 2.5));
    CHECK(circle->normal == Vec3::UnitZ());

    // Points over each other are the same point on the plane.
    const auto refused = fem::geom::circleTwoPoints({1.0, 2.0, 3.0}, {1.0, 2.0, 9.0}, kTol);
    REQUIRE_FALSE(refused.has_value());
    CHECK(refused.error() == ConstructionError::Coincident);
}

TEST_CASE("circleThreePoints passes through the points, in their plane, the normal up",
          "[geom][construction]")
{
    std::mt19937 random(16014);
    const double offset = GENERATE(0.0, 1e6);
    const double size = GENERATE(1e-3, 1.0, 1e3);
    for (int i = 0; i < 50; ++i) {
        const Vec3 shift = Vec3::Constant(offset);
        const Vec3 a = shift + randomPoint(random, size);
        const Vec3 b = shift + randomPoint(random, size);
        const Vec3 c = shift + randomPoint(random, size);
        const auto circle = fem::geom::circleThreePoints(a, b, c, kTol * size);
        REQUIRE(circle.has_value());
        const double scale = offset + size;
        CHECK(near((a - circle->center).norm(), circle->radius, scale));
        CHECK(near((b - circle->center).norm(), circle->radius, scale));
        CHECK(near((c - circle->center).norm(), circle->radius, scale));
        CHECK(near(circle->normal.norm(), 1.0));
        CHECK(std::abs(circle->normal.dot((b - a).normalized())) <= 1e-9);
        CHECK(std::abs(circle->normal.dot((c - a).normalized())) <= 1e-9);
        CHECK(circle->normal.z() > 0.0);
    }
}

TEST_CASE("circleThreePoints turns the normal of a vertical plane to +X, else to +Y",
          "[geom][construction]")
{
    // The plane x = 5, the points clockwise and counterclockwise seen from +X.
    const Vec3 a{5.0, 0.0, 0.0};
    const Vec3 b{5.0, 1.0, 0.0};
    const Vec3 c{5.0, 0.0, 1.0};
    CHECK(fem::geom::circleThreePoints(a, b, c, kTol)->normal == Vec3::UnitX());
    CHECK(fem::geom::circleThreePoints(a, c, b, kTol)->normal == Vec3::UnitX());
    // The plane y = 2.
    const Vec3 d{0.0, 2.0, 0.0};
    const Vec3 e{1.0, 2.0, 0.0};
    const Vec3 f{0.0, 2.0, 1.0};
    CHECK(fem::geom::circleThreePoints(d, e, f, kTol)->normal == Vec3::UnitY());
    CHECK(fem::geom::circleThreePoints(d, f, e, kTol)->normal == Vec3::UnitY());
    // A plane z = const seen from below still gives +Z.
    const auto down =
        fem::geom::circleThreePoints({1.0, 0.0, 7.0}, {-1.0, 0.0, 7.0}, {0.0, 1.0, 7.0}, kTol);
    REQUIRE(down.has_value());
    CHECK(down->normal == Vec3::UnitZ());
    CHECK(near(down->center, Vec3(0.0, 0.0, 7.0)));
    CHECK(near(down->radius, 1.0));
}

TEST_CASE("circleThreePoints refuses coincident and collinear points", "[geom][construction]")
{
    const Vec3 a{1.0, 1.0, 1.0};
    const Vec3 b{2.0, 3.0, 4.0};
    const Vec3 tiny{kTol / 2.0, 0.0, 0.0};
    CHECK(fem::geom::circleThreePoints(a, a + tiny, b, kTol).error() ==
          ConstructionError::Coincident);
    CHECK(fem::geom::circleThreePoints(a, b, b + tiny, kTol).error() ==
          ConstructionError::Coincident);
    CHECK(fem::geom::circleThreePoints(a, b, a + tiny, kTol).error() ==
          ConstructionError::Coincident);
    // On a line, and off it by less than the tolerance.
    const Vec3 d = b - a;
    CHECK(fem::geom::circleThreePoints(a, b, a + 2.5 * d, kTol).error() ==
          ConstructionError::Collinear);
    CHECK(fem::geom::circleThreePoints(a, b, a + 2.5 * d + Vec3(0.0, 0.0, 1e-10), kTol).error() ==
          ConstructionError::Collinear);
    CHECK(fem::geom::circleThreePoints(a, b, a + 2.5 * d + Vec3(0.0, 0.0, 1e-3), kTol).has_value());
}

TEST_CASE("arcThreePoints runs counterclockwise, or keeps a clockwise arc with its ends swapped",
          "[geom][construction]")
{
    const Vec3 east{1.0, 0.0, 0.0};
    const Vec3 north{0.0, 1.0, 0.0};
    const Vec3 middle = Vec3(1.0, 1.0, 0.0).normalized();
    const Vec3 west{-1.0, 0.0, 0.0};

    SECTION("counterclockwise")
    {
        const auto arc = fem::geom::arcThreePoints(east, middle, north, kTol);
        REQUIRE(arc.has_value());
        CHECK(arc->normal == Vec3::UnitZ());
        CHECK(near(arc->center, Vec3::Zero()));
        CHECK(near(arc->radius, 1.0));
        CHECK(near(arc->startAngle, 0.0));
        CHECK(near(arc->endAngle, kPi / 2.0));
    }
    SECTION("clockwise, kept from the end")
    {
        const auto arc = fem::geom::arcThreePoints(north, middle, east, kTol);
        REQUIRE(arc.has_value());
        CHECK(arc->normal == Vec3::UnitZ());
        CHECK(near(arc->startAngle, 0.0));
        CHECK(near(arc->endAngle, kPi / 2.0));
    }
    SECTION("through the far side")
    {
        const auto arc = fem::geom::arcThreePoints(east, west, north, kTol);
        REQUIRE(arc.has_value());
        CHECK(near(startOf(*arc), north));
        CHECK(near(endOf(*arc), east));
        CHECK(near(sweepOf(*arc), 1.5 * kPi));
        CHECK(inside(*arc, kPi));
    }
}

TEST_CASE("arcThreePoints passes through its points in any plane", "[geom][construction]")
{
    std::mt19937 random(16141);
    const double offset = GENERATE(0.0, 1e6);
    const double size = GENERATE(1e-3, 1.0, 1e3);
    for (int i = 0; i < 50; ++i) {
        const Vec3 shift = Vec3::Constant(offset);
        const Vec3 s = shift + randomPoint(random, size);
        const Vec3 p = shift + randomPoint(random, size);
        const Vec3 e = shift + randomPoint(random, size);
        const auto arc = fem::geom::arcThreePoints(s, p, e, kTol * size);
        REQUIRE(arc.has_value());
        const double scale = offset + size;
        CHECK(arc->normal.z() > 0.0);
        CHECK(near(arc->normal.norm(), 1.0));
        CHECK(std::abs(arc->normal.dot((p - s).normalized())) <= 1e-9);
        // The ends are the given ones, in one order or the other.
        const bool forward = near(startOf(*arc), s, scale) && near(endOf(*arc), e, scale);
        const bool backward = near(startOf(*arc), e, scale) && near(endOf(*arc), s, scale);
        CHECK((forward || backward));
        // The point given lies on the arc, between the ends.
        const auto frame = planeFrame(arc->normal);
        const Vec3 v = p - arc->center;
        CHECK(near(v.norm(), arc->radius, scale));
        CHECK(inside(*arc, std::atan2(v.dot(frame.y), v.dot(frame.x))));
    }
}

TEST_CASE("arcThreePoints refuses coincident and collinear points", "[geom][construction]")
{
    const Vec3 a{0.0, 0.0, 0.0};
    const Vec3 b{1.0, 1.0, 0.0};
    CHECK(fem::geom::arcThreePoints(a, b, a, kTol).error() == ConstructionError::Coincident);
    CHECK(fem::geom::arcThreePoints(a, a, b, kTol).error() == ConstructionError::Coincident);
    CHECK(fem::geom::arcThreePoints(a, b, 2.0 * b, kTol).error() == ConstructionError::Collinear);
    // The middle point beyond the end is still on the line.
    CHECK(fem::geom::arcThreePoints(a, 3.0 * b, 2.0 * b, kTol).error() ==
          ConstructionError::Collinear);
}

TEST_CASE("arcStartCenterEnd runs counterclockwise to the ray through the end",
          "[geom][construction]")
{
    // The center and the end are projected onto the plane z = 1.
    const Vec3 s{2.0, 0.0, 1.0};
    const auto arc = fem::geom::arcStartCenterEnd(s, {0.0, 0.0, 7.0}, {0.0, -5.0, -3.0}, kTol);
    REQUIRE(arc.has_value());
    CHECK(arc->normal == Vec3::UnitZ());
    CHECK(near(arc->center, Vec3(0.0, 0.0, 1.0)));
    CHECK(near(arc->radius, 2.0));
    CHECK(near(startOf(*arc), s));
    CHECK(near(endOf(*arc), Vec3(0.0, -2.0, 1.0)));
    CHECK(near(sweepOf(*arc), 1.5 * kPi));

    const Vec3 c{0.0, 0.0, 1.0};
    CHECK(fem::geom::arcStartCenterEnd(s, s, {0.0, 1.0, 1.0}, kTol).error() ==
          ConstructionError::ZeroLength);
    CHECK(fem::geom::arcStartCenterEnd(s, c, c, kTol).error() == ConstructionError::Coincident);
    // An end on the ray of the start: the ends meet.
    CHECK(fem::geom::arcStartCenterEnd(s, c, {5.0, 0.0, 1.0}, kTol).error() ==
          ConstructionError::BadAngle);
}

TEST_CASE("arcStartCenterAngle turns the start by the angle, each way", "[geom][construction]")
{
    const Vec3 c{10.0, 20.0, 5.0};
    const Vec3 s = c + Vec3(3.0, 0.0, 0.0);

    const auto left = fem::geom::arcStartCenterAngle(s, c, kPi / 2.0, kTol);
    REQUIRE(left.has_value());
    CHECK(near(startOf(*left), s, 20.0));
    CHECK(near(endOf(*left), c + Vec3(0.0, 3.0, 0.0), 20.0));
    CHECK(near(sweepOf(*left), kPi / 2.0));

    const auto right = fem::geom::arcStartCenterAngle(s, c, -kPi / 2.0, kTol);
    REQUIRE(right.has_value());
    CHECK(near(startOf(*right), c + Vec3(0.0, -3.0, 0.0), 20.0));
    CHECK(near(endOf(*right), s, 20.0));
    CHECK(near(sweepOf(*right), kPi / 2.0));

    const double bad = GENERATE(0.0, 2.0 * kPi, -2.0 * kPi, 7.0, std::nan(""));
    CHECK(fem::geom::arcStartCenterAngle(s, c, bad, kTol).error() == ConstructionError::BadAngle);
    CHECK(fem::geom::arcStartCenterAngle(s, s, 1.0, kTol).error() == ConstructionError::ZeroLength);
}

TEST_CASE("arcStartCenterChord gives the minor arc for a positive chord, the major for a negative",
          "[geom][construction]")
{
    const Vec3 c{0.0, 0.0, 0.0};
    const Vec3 s{1.0, 0.0, 0.0};
    const double root2 = std::numbers::sqrt2;

    const auto minor = fem::geom::arcStartCenterChord(s, c, root2, kTol);
    REQUIRE(minor.has_value());
    CHECK(near(startOf(*minor), s));
    CHECK(near(endOf(*minor), Vec3::UnitY()));
    CHECK(near(sweepOf(*minor), kPi / 2.0));

    const auto major = fem::geom::arcStartCenterChord(s, c, -root2, kTol);
    REQUIRE(major.has_value());
    CHECK(near(startOf(*major), s));
    CHECK(near(endOf(*major), -Vec3::UnitY()));
    CHECK(near(sweepOf(*major), 1.5 * kPi));

    // The diameter, and a chord longer by less than the tolerance.
    CHECK(near(sweepOf(*fem::geom::arcStartCenterChord(s, c, 2.0, kTol)), kPi));
    CHECK(near(sweepOf(*fem::geom::arcStartCenterChord(s, c, 2.0 + kTol / 2.0, kTol)), kPi));
    CHECK(fem::geom::arcStartCenterChord(s, c, 2.1, kTol).error() == ConstructionError::BadRatio);
    CHECK(fem::geom::arcStartCenterChord(s, c, 0.0, kTol).error() == ConstructionError::ZeroLength);
    CHECK(fem::geom::arcStartCenterChord(s, s, 1.0, kTol).error() == ConstructionError::ZeroLength);
}

TEST_CASE("arcStartEndRadius gives the minor arc for a positive radius, the major for a negative",
          "[geom][construction]")
{
    const Vec3 s{0.0, 0.0, 0.0};
    const Vec3 e{2.0, 0.0, 4.0}; // projected onto z = 0
    const Vec3 end{2.0, 0.0, 0.0};
    const double root2 = std::numbers::sqrt2;

    const auto minor = fem::geom::arcStartEndRadius(s, e, root2, kTol);
    REQUIRE(minor.has_value());
    CHECK(minor->normal == Vec3::UnitZ());
    CHECK(near(minor->center, Vec3(1.0, 1.0, 0.0)));
    CHECK(near(minor->radius, root2));
    CHECK(near(startOf(*minor), s));
    CHECK(near(endOf(*minor), end));
    CHECK(near(sweepOf(*minor), kPi / 2.0));

    const auto major = fem::geom::arcStartEndRadius(s, e, -root2, kTol);
    REQUIRE(major.has_value());
    CHECK(near(major->center, Vec3(1.0, -1.0, 0.0)));
    CHECK(near(startOf(*major), s));
    CHECK(near(endOf(*major), end));
    CHECK(near(sweepOf(*major), 1.5 * kPi));

    // Half the chord, and less by under the tolerance: the half circle.
    CHECK(near(fem::geom::arcStartEndRadius(s, e, 1.0, kTol)->center, Vec3(1.0, 0.0, 0.0)));
    CHECK(near(sweepOf(*fem::geom::arcStartEndRadius(s, e, 1.0 - kTol / 2.0, kTol)), kPi));
    CHECK(fem::geom::arcStartEndRadius(s, e, 0.9, kTol).error() == ConstructionError::BadRatio);
    CHECK(fem::geom::arcStartEndRadius(s, e, 0.0, kTol).error() == ConstructionError::ZeroLength);
    CHECK(fem::geom::arcStartEndRadius(s, {0.0, 0.0, 3.0}, 1.0, kTol).error() ==
          ConstructionError::Coincident);
}

TEST_CASE("arcStartEndAngle runs counterclockwise for a positive angle, clockwise for a negative",
          "[geom][construction]")
{
    const Vec3 s{0.0, 0.0, 0.0};
    const Vec3 e{2.0, 0.0, 0.0};

    const auto left = fem::geom::arcStartEndAngle(s, e, kPi / 2.0, kTol);
    REQUIRE(left.has_value());
    CHECK(near(left->center, Vec3(1.0, 1.0, 0.0)));
    CHECK(near(startOf(*left), s));
    CHECK(near(endOf(*left), e));
    CHECK(near(sweepOf(*left), kPi / 2.0));

    // Clockwise from s: kept from e, bulging up.
    const auto right = fem::geom::arcStartEndAngle(s, e, -kPi / 2.0, kTol);
    REQUIRE(right.has_value());
    CHECK(near(right->center, Vec3(1.0, -1.0, 0.0)));
    CHECK(near(startOf(*right), e));
    CHECK(near(endOf(*right), s));
    CHECK(inside(*right, kPi / 2.0));

    const auto large = fem::geom::arcStartEndAngle(s, e, 1.5 * kPi, kTol);
    REQUIRE(large.has_value());
    CHECK(near(large->center, Vec3(1.0, -1.0, 0.0)));
    CHECK(near(sweepOf(*large), 1.5 * kPi));

    const double bad = GENERATE(0.0, 2.0 * kPi, -7.0, std::nan(""));
    CHECK(fem::geom::arcStartEndAngle(s, e, bad, kTol).error() == ConstructionError::BadAngle);
    CHECK(fem::geom::arcStartEndAngle(s, s, 1.0, kTol).error() == ConstructionError::Coincident);
}

TEST_CASE("arcStartEndDirection is tangent to the direction at the start", "[geom][construction]")
{
    const Vec3 s{0.0, 0.0, 3.0};
    const Vec3 e{1.0, 1.0, 10.0}; // projected onto z = 3
    const Vec3 end{1.0, 1.0, 3.0};

    SECTION("to the left: counterclockwise")
    {
        const auto arc = fem::geom::arcStartEndDirection(s, e, {1.0, 0.0, 0.0}, kTol);
        REQUIRE(arc.has_value());
        CHECK(near(arc->center, Vec3(0.0, 1.0, 3.0)));
        CHECK(near(arc->radius, 1.0));
        CHECK(near(startOf(*arc), s));
        CHECK(near(endOf(*arc), end));
        CHECK(near(sweepOf(*arc), kPi / 2.0));
        CHECK(near(tangentAt(*arc, arc->startAngle), Vec3::UnitX()));
    }
    SECTION("to the right: clockwise, kept from the end")
    {
        const auto arc = fem::geom::arcStartEndDirection(s, e, {-2.0, 0.0, 5.0}, kTol);
        REQUIRE(arc.has_value());
        CHECK(near(arc->center, Vec3(0.0, 1.0, 3.0)));
        CHECK(near(startOf(*arc), end));
        CHECK(near(endOf(*arc), s));
        CHECK(near(sweepOf(*arc), 1.5 * kPi));
        // Run backward, the arc leaves s along the direction.
        CHECK(near(-tangentAt(*arc, arc->endAngle), -Vec3::UnitX()));
    }
    SECTION("refusals")
    {
        CHECK(fem::geom::arcStartEndDirection(s, e, {1.0, 1.0, 0.0}, kTol).error() ==
              ConstructionError::Collinear);
        CHECK(fem::geom::arcStartEndDirection(s, e, {-1.0, -1.0, 0.0}, kTol).error() ==
              ConstructionError::Collinear);
        CHECK(fem::geom::arcStartEndDirection(s, e, {0.0, 0.0, 1.0}, kTol).error() ==
              ConstructionError::ZeroLength);
        CHECK(fem::geom::arcStartEndDirection(s, {0.0, 0.0, 9.0}, {1.0, 0.0, 0.0}, kTol).error() ==
              ConstructionError::Coincident);
    }
}

TEST_CASE("The arcs by two points end on their points far from the origin and at any scale",
          "[geom][construction]")
{
    std::mt19937 random(16008);
    std::uniform_real_distribution<double> angle(-1.9 * kPi, 1.9 * kPi);
    const double offset = GENERATE(0.0, 1e6);
    const double size = GENERATE(1e-3, 1.0, 1e3);
    for (int i = 0; i < 50; ++i) {
        const Vec3 shift = Vec3::Constant(offset);
        Vec3 s = shift + randomPoint(random, size);
        Vec3 e = shift + randomPoint(random, size);
        e.z() = s.z();
        const double tol = kTol * size;
        const double scale = offset + size;
        double a = angle(random);
        if (std::abs(a) < 0.1) {
            a = 0.1;
        }
        const auto byAngle = fem::geom::arcStartEndAngle(s, e, a, tol);
        REQUIRE(byAngle.has_value());
        const bool forward = a > 0.0;
        CHECK(near(startOf(*byAngle), forward ? s : e, scale));
        CHECK(near(endOf(*byAngle), forward ? e : s, scale));
        // An angle from points far off: the error of the points over the
        // radius.
        const double angular = 10.0 * scale / byAngle->radius;
        CHECK(near(sweepOf(*byAngle), std::abs(a), angular));

        // The same arc by its radius (the sign: minor or major) and, from
        // its tangent at s, by the direction.
        if (forward) {
            const double r = a < kPi ? byAngle->radius : -byAngle->radius;
            const auto byRadius = fem::geom::arcStartEndRadius(s, e, r, tol);
            REQUIRE(byRadius.has_value());
            CHECK(near(byRadius->center, byAngle->center, scale * 1e3));
            const auto byDirection = fem::geom::arcStartEndDirection(
                s, e, tangentAt(*byAngle, byAngle->startAngle), tol);
            REQUIRE(byDirection.has_value());
            CHECK(near(byDirection->center, byAngle->center, scale * 1e3));
            CHECK(near(sweepOf(*byDirection), a, angular));
        }
    }
}
