#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <numeric>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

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

// Feature 016, T15 (design §5.4; REQ-016-06, 09, 11, 12, 13): the ellipse,
// the rectangle, the polygon and the bulges of the PLINE.

namespace {

using fem::geom::EllipseEntity;
using fem::geom::PolygonFit;
using fem::geom::PolylineCurve;
using fem::geom::PolylineEntity;

// Where `p` falls on the ellipse: (x / a)^2 + (y / b)^2, 1 on it.
double onEllipse(const EllipseEntity& e, const Vec3& p)
{
    const Vec3 x = e.majorAxis.normalized();
    const Vec3 y = e.normal.normalized().cross(x);
    const double a = e.majorAxis.norm();
    const double b = e.ratio * a;
    const Vec3 v = p - e.center;
    return std::pow(v.dot(x) / a, 2) + std::pow(v.dot(y) / b, 2);
}

// The point of the ellipse at the eccentric anomaly t.
Vec3 ellipsePoint(const EllipseEntity& e, double t)
{
    const Vec3 x = e.majorAxis.normalized();
    const Vec3 y = e.normal.normalized().cross(x);
    const double a = e.majorAxis.norm();
    return e.center + a * std::cos(t) * x + e.ratio * a * std::sin(t) * y;
}

// Twice the signed area of the polygon seen from +Z.
double signedArea(const PolylineEntity& p)
{
    double area = 0.0;
    const std::size_t n = p.vertices.size();
    for (std::size_t k = 0; k < n; ++k) {
        const Vec3& a = p.vertices[k];
        const Vec3& b = p.vertices[(k + 1) % n];
        area += a.x() * b.y() - a.y() * b.x();
    }
    return area;
}

// Whether the closed polyline is a regular polygon about `center`: all
// vertices at one radius, all sides alike, counterclockwise, flat.
bool regular(const PolylineEntity& p, const Vec3& center, double scale)
{
    const std::size_t n = p.vertices.size();
    const double radius = (p.vertices[0] - center).norm();
    const double side = (p.vertices[1] - p.vertices[0]).norm();
    bool ok = p.closed && p.bulges.empty() && p.normal == Vec3::UnitZ() && signedArea(p) > 0.0;
    for (std::size_t k = 0; k < n; ++k) {
        const Vec3& a = p.vertices[k];
        const Vec3& b = p.vertices[(k + 1) % n];
        ok = ok && near((a - center).norm(), radius, scale) && near((b - a).norm(), side, scale) &&
             a.z() == center.z();
    }
    return ok;
}

} // namespace

TEST_CASE("ellipseAxisEnds keeps the longer axis as the major one", "[geom][construction]")
{
    const Vec3 a{0.0, 0.0, 2.0};
    const Vec3 b{4.0, 0.0, 5.0}; // projected onto z = 2
    const Vec3 end{4.0, 0.0, 2.0};

    const auto slim = fem::geom::ellipseAxisEnds(a, b, 1.0, kTol);
    REQUIRE(slim.has_value());
    CHECK(near(slim->center, Vec3(2.0, 0.0, 2.0)));
    CHECK(near(slim->majorAxis, Vec3(2.0, 0.0, 0.0)));
    CHECK(near(slim->ratio, 0.5));
    CHECK(slim->normal == Vec3::UnitZ());
    CHECK(slim->startParameter == 0.0);
    CHECK(slim->endParameter == 2.0 * kPi);

    // The other half axis longer: the major axis turns across a-b.
    const auto swapped = fem::geom::ellipseAxisEnds(a, b, 3.0, kTol);
    REQUIRE(swapped.has_value());
    CHECK(near(swapped->majorAxis, Vec3(0.0, 3.0, 0.0)));
    CHECK(near(swapped->ratio, 2.0 / 3.0));
    CHECK(near(onEllipse(*swapped, a), 1.0));
    CHECK(near(onEllipse(*swapped, end), 1.0));
    CHECK(near(onEllipse(*swapped, Vec3(2.0, 3.0, 2.0)), 1.0));

    // Equal axes: the circle, ratio 1.
    CHECK(near(fem::geom::ellipseAxisEnds(a, b, 2.0, kTol)->ratio, 1.0));

    CHECK(fem::geom::ellipseAxisEnds(a, {0.0, 0.0, 9.0}, 1.0, kTol).error() ==
          ConstructionError::Coincident);
    const double bad = GENERATE(0.0, -1.0, kTol, std::nan(""), HUGE_VAL);
    CHECK(fem::geom::ellipseAxisEnds(a, b, bad, kTol).error() == ConstructionError::ZeroLength);
}

TEST_CASE("ellipseCenter takes the center and one axis end", "[geom][construction]")
{
    const Vec3 c{1.0, 1.0, 0.0};
    const auto tall = fem::geom::ellipseCenter(c, {1.0, 4.0, 7.0}, 1.0, kTol);
    REQUIRE(tall.has_value());
    CHECK(tall->center == c);
    CHECK(near(tall->majorAxis, Vec3(0.0, 3.0, 0.0)));
    CHECK(near(tall->ratio, 1.0 / 3.0));

    const auto swapped = fem::geom::ellipseCenter(c, {1.0, 4.0, 0.0}, 6.0, kTol);
    REQUIRE(swapped.has_value());
    CHECK(near(swapped->majorAxis, Vec3(-6.0, 0.0, 0.0)));
    CHECK(near(swapped->ratio, 0.5));
    CHECK(near(onEllipse(*swapped, {1.0, 4.0, 0.0}), 1.0));

    CHECK(fem::geom::ellipseCenter(c, c, 1.0, kTol).error() == ConstructionError::ZeroLength);
    CHECK(fem::geom::ellipseCenter(c, {1.0, 4.0, 0.0}, 0.0, kTol).error() ==
          ConstructionError::ZeroLength);
}

TEST_CASE("ellipseArc turns the angles from the major axis into eccentric anomalies",
          "[geom][construction]")
{
    // The major axis along (1, 1), ratio 1/2.
    const Vec3 c{5.0, -3.0, 2.0};
    const Vec3 axis = Vec3(3.0, 3.0, 0.0);
    const auto full = fem::geom::ellipseCenter(c, c + axis, axis.norm() / 2.0, kTol);
    REQUIRE(full.has_value());

    const double start = GENERATE(0.0, kPi / 4.0, 2.0, -2.5, 3.0);
    const double end = start + GENERATE(0.3, kPi / 2.0, 4.0, 6.0);
    const auto arc = fem::geom::ellipseArc(*full, start, end);
    REQUIRE(arc.has_value());
    CHECK(arc->center == full->center);
    CHECK(arc->majorAxis == full->majorAxis);
    CHECK(arc->ratio == full->ratio);
    // Each end is on the ray at its angle from the major axis.
    const Vec3 x = axis.normalized();
    const Vec3 y = Vec3::UnitZ().cross(x);
    for (const auto& [angle, parameter] :
         {std::pair{start, arc->startParameter}, std::pair{end, arc->endParameter}}) {
        const Vec3 v = ellipsePoint(*arc, parameter) - c;
        const Vec3 ray = std::cos(angle) * x + std::sin(angle) * y;
        CHECK(std::abs(v.normalized().cross(ray).z()) <= 1e-12);
        CHECK(v.dot(ray) > 0.0);
    }
    // The sweep runs counterclockwise from the start to the end angle.
    CHECK(arcSweep(arc->startParameter, arc->endParameter) < 2.0 * kPi);
    CHECK((arcSweep(start, end) < kPi) == (arcSweep(arc->startParameter, arc->endParameter) < kPi));
}

TEST_CASE("ellipseArc refuses no arc, a full turn and a bad ratio", "[geom][construction]")
{
    const auto full = fem::geom::ellipseCenter(Vec3::Zero(), {2.0, 0.0, 0.0}, 1.0, kTol);
    REQUIRE(full.has_value());
    CHECK(fem::geom::ellipseArc(*full, 1.0, 1.0).error() == ConstructionError::BadAngle);
    CHECK(fem::geom::ellipseArc(*full, 0.0, 2.0 * kPi).error() == ConstructionError::BadAngle);
    CHECK(fem::geom::ellipseArc(*full, 0.0, std::nan("")).error() == ConstructionError::BadAngle);
    EllipseEntity bad = *full;
    bad.ratio = GENERATE(0.0, 1.5, std::nan(""));
    CHECK(fem::geom::ellipseArc(bad, 0.0, 1.0).error() == ConstructionError::BadRatio);
}

TEST_CASE("rectangle runs counterclockwise from the first corner, its sides along X and Y",
          "[geom][construction]")
{
    const Vec3 corner{1.0, 2.0, 3.0};
    const double dx = GENERATE(4.0, -4.0);
    const double dy = GENERATE(5.0, -5.0);
    const auto rect = fem::geom::rectangle(corner, corner + Vec3(dx, dy, 9.0), kTol);
    REQUIRE(rect.has_value());
    CHECK(rect->closed);
    CHECK(rect->bulges.empty());
    CHECK(rect->normal == Vec3::UnitZ());
    REQUIRE(rect->vertices.size() == 4);
    CHECK(rect->vertices[0] == corner);
    CHECK(rect->vertices[2] == corner + Vec3(dx, dy, 0.0));
    CHECK(near(signedArea(*rect), 2.0 * 20.0, 100.0));
    for (std::size_t k = 0; k < 4; ++k) {
        const Vec3 side = rect->vertices[(k + 1) % 4] - rect->vertices[k];
        CHECK((side.x() == 0.0) != (side.y() == 0.0));
        CHECK(side.z() == 0.0);
    }
}

TEST_CASE("rectangle refuses a side at or below the tolerance", "[geom][construction]")
{
    const Vec3 corner{1.0, 2.0, 3.0};
    CHECK(fem::geom::rectangle(corner, corner + Vec3(kTol / 2.0, 5.0, 0.0), kTol).error() ==
          ConstructionError::ZeroLength);
    CHECK(fem::geom::rectangle(corner, corner + Vec3(4.0, -kTol / 2.0, 0.0), kTol).error() ==
          ConstructionError::ZeroLength);
    CHECK(fem::geom::rectangle(corner, corner + Vec3(0.0, 0.0, 4.0), kTol).error() ==
          ConstructionError::ZeroLength);
}

TEST_CASE("polygonCenter inscribed starts at the radius point", "[geom][construction]")
{
    const int sides = GENERATE(3, 5, 6, 7, 1024);
    const Vec3 c{10.0, -4.0, 2.0};
    const Vec3 p = c + Vec3(3.0, 1.0, 5.0); // projected onto z = 2
    const auto polygon = fem::geom::polygonCenter(sides, c, p, PolygonFit::Inscribed, kTol);
    REQUIRE(polygon.has_value());
    REQUIRE(polygon->vertices.size() == static_cast<std::size_t>(sides));
    CHECK(polygon->vertices[0] == c + Vec3(3.0, 1.0, 0.0));
    CHECK(regular(*polygon, c, 20.0));
    CHECK(near((polygon->vertices[1] - c).norm(), std::sqrt(10.0), 20.0));
}

TEST_CASE("polygonCenter circumscribed has the radius point in the middle of its first side",
          "[geom][construction]")
{
    const auto square =
        fem::geom::polygonCenter(4, Vec3::Zero(), {1.0, 0.0, 0.0}, PolygonFit::Circumscribed, kTol);
    REQUIRE(square.has_value());
    REQUIRE(square->vertices.size() == 4);
    CHECK(near(square->vertices[0], Vec3(1.0, -1.0, 0.0)));
    CHECK(near(square->vertices[1], Vec3(1.0, 1.0, 0.0)));
    CHECK(near(square->vertices[2], Vec3(-1.0, 1.0, 0.0)));
    CHECK(near(square->vertices[3], Vec3(-1.0, -1.0, 0.0)));

    const int sides = GENERATE(3, 7, 1024);
    const Vec3 c{1e6, 2e6, 3.0};
    const Vec3 p = c + Vec3(-2.0, 5.0, 0.0);
    const auto polygon = fem::geom::polygonCenter(sides, c, p, PolygonFit::Circumscribed, kTol);
    REQUIRE(polygon.has_value());
    CHECK(regular(*polygon, c, 1e7));
    CHECK(near((polygon->vertices[0] + polygon->vertices[1]) / 2.0, p, 1e7));
}

TEST_CASE("polygonEdge builds the polygon on the left of its side", "[geom][construction]")
{
    const auto square = fem::geom::polygonEdge(4, Vec3::Zero(), {1.0, 0.0, 6.0}, kTol);
    REQUIRE(square.has_value());
    REQUIRE(square->vertices.size() == 4);
    CHECK(square->vertices[0] == Vec3::Zero());
    CHECK(square->vertices[1] == Vec3::UnitX());
    CHECK(near(square->vertices[2], Vec3(1.0, 1.0, 0.0)));
    CHECK(near(square->vertices[3], Vec3(0.0, 1.0, 0.0)));

    const auto triangle = fem::geom::polygonEdge(3, Vec3::UnitX(), Vec3::Zero(), kTol);
    REQUIRE(triangle.has_value());
    CHECK(near(triangle->vertices[2], Vec3(0.5, -std::sqrt(3.0) / 2.0, 0.0)));

    const int sides = GENERATE(3, 8, 1024);
    const Vec3 a{-7.0, 3.0, 1.0};
    const Vec3 b{-5.0, 4.0, 1.0};
    const auto polygon = fem::geom::polygonEdge(sides, a, b, kTol);
    REQUIRE(polygon.has_value());
    const Vec3 center =
        std::accumulate(polygon->vertices.begin(), polygon->vertices.end(), Vec3(Vec3::Zero())) /
        static_cast<double>(sides);
    CHECK(regular(*polygon, center, 10.0));
    CHECK(polygon->vertices[1] == b);
}

TEST_CASE("The polygons refuse a side count out of 3 to 1024 and a zero size",
          "[geom][construction]")
{
    const int sides = GENERATE(-1, 0, 2, 1025);
    const Vec3 c{1.0, 1.0, 0.0};
    CHECK(
        fem::geom::polygonCenter(sides, c, {2.0, 1.0, 0.0}, PolygonFit::Inscribed, kTol).error() ==
        ConstructionError::BadSides);
    CHECK(fem::geom::polygonEdge(sides, c, {2.0, 1.0, 0.0}, kTol).error() ==
          ConstructionError::BadSides);
    CHECK(
        fem::geom::polygonCenter(5, c, {1.0, 1.0, 4.0}, PolygonFit::Circumscribed, kTol).error() ==
        ConstructionError::ZeroLength);
    CHECK(fem::geom::polygonEdge(5, c, {1.0, 1.0, 4.0}, kTol).error() ==
          ConstructionError::ZeroLength);
}

TEST_CASE("tangentBulge gives the arc tangent to the direction at its start",
          "[geom][construction]")
{
    const Vec3 from = Vec3::Zero();
    const Vec3 t = Vec3::UnitX();
    const Vec3 n = Vec3::UnitZ();
    CHECK(near(*fem::geom::tangentBulge(from, t, {1.0, 1.0, 0.0}, n, kTol), std::sqrt(2.0) - 1.0));
    CHECK(near(*fem::geom::tangentBulge(from, t, {1.0, -1.0, 0.0}, n, kTol), 1.0 - std::sqrt(2.0)));
    CHECK(near(*fem::geom::tangentBulge(from, t, {0.0, 2.0, 0.0}, n, kTol), 1.0));
    CHECK(*fem::geom::tangentBulge(from, t, {2.0, 0.0, 0.0}, n, kTol) == 0.0);
    // Behind and to the side: more than a half circle.
    CHECK(*fem::geom::tangentBulge(from, t, {-1.0, 1.0, 0.0}, n, kTol) > 1.0);
}

TEST_CASE("tangentBulge is tangent in a tilted plane far from the origin", "[geom][construction]")
{
    std::mt19937 random(16015);
    for (int i = 0; i < 100; ++i) {
        const Vec3 normal = randomPoint(random, 1.0);
        const auto frame = planeFrame(normal);
        const Vec3 from = Vec3::Constant(1e5) + randomPoint(random, 10.0);
        const Vec3 d = randomPoint(random, 10.0);
        const Vec3 to = from + d.x() * frame.x + d.y() * frame.y;
        const Vec3 t = d.z() * frame.x + d.x() * frame.y + normal; // off-plane part dropped
        const auto bulge = fem::geom::tangentBulge(from, t, to, normal, kTol * 1e5);
        REQUIRE(bulge.has_value());
        const PolylineCurve curve({from, to}, false, {*bulge}, normal);
        const Vec3 start = curve.derivatives(0.0).first.normalized();
        const Vec3 want = (t - t.dot(frame.z) * frame.z).normalized();
        CHECK((start - want).norm() <= 1e-9);
    }
}

TEST_CASE("tangentBulge refuses the end behind the tangent, out of the plane or on the start",
          "[geom][construction]")
{
    const Vec3 from{1.0, 1.0, 1.0};
    const Vec3 n = Vec3::UnitZ();
    CHECK(
        fem::geom::tangentBulge(from, Vec3::UnitX(), from - Vec3(3.0, 0.0, 0.0), n, kTol).error() ==
        ConstructionError::Collinear);
    CHECK(fem::geom::tangentBulge(from, Vec3::UnitX(), from + Vec3(1.0, 1.0, 2.0 * kTol), n, kTol)
              .error() == ConstructionError::OutOfPlane);
    CHECK(fem::geom::tangentBulge(from, Vec3::UnitX(), from + Vec3(1.0, 1.0, kTol / 2.0), n, kTol)
              .has_value());
    CHECK(fem::geom::tangentBulge(from, Vec3::UnitX(), from, n, kTol).error() ==
          ConstructionError::Coincident);
    CHECK(fem::geom::tangentBulge(from, Vec3::UnitZ(), from + Vec3::UnitY(), n, kTol).error() ==
          ConstructionError::ZeroLength);
    CHECK(fem::geom::tangentBulge(from, Vec3::UnitX(), from + Vec3::UnitY(), Vec3::Zero(), kTol)
              .error() == ConstructionError::ZeroLength);
}

TEST_CASE("threePointBulge gives the arc through the middle point", "[geom][construction]")
{
    const Vec3 n = Vec3::UnitZ();
    const Vec3 from = Vec3::Zero();
    const Vec3 to{2.0, 0.0, 0.0};
    // Through the right of the chord: counterclockwise, the half circle.
    CHECK(near(*fem::geom::threePointBulge(from, {1.0, -1.0, 0.0}, to, n, kTol), 1.0));
    CHECK(near(*fem::geom::threePointBulge(from, {1.0, 1.0, 0.0}, to, n, kTol), -1.0));
    // A quarter circle about (1, 1).
    const Vec3 quarter = Vec3(1.0, 1.0, 0.0) - std::numbers::sqrt2 * Vec3::UnitY();
    CHECK(near(*fem::geom::threePointBulge(from, quarter, to, n, kTol), std::tan(kPi / 8.0)));

    std::mt19937 random(16151);
    for (int i = 0; i < 100; ++i) {
        const Vec3 normal = randomPoint(random, 1.0);
        const auto frame = planeFrame(normal);
        const Vec3 origin = Vec3::Constant(-1e5) + randomPoint(random, 10.0);
        const auto inPlane = [&](const Vec3& v) {
            return origin + v.x() * frame.x + v.y() * frame.y;
        };
        const Vec3 a = inPlane(randomPoint(random, 10.0));
        const Vec3 p = inPlane(randomPoint(random, 10.0));
        const Vec3 b = inPlane(randomPoint(random, 10.0));
        const auto bulge = fem::geom::threePointBulge(a, p, b, normal, kTol * 1e5);
        REQUIRE(bulge.has_value());
        const PolylineCurve curve({a, b}, false, {*bulge}, normal);
        REQUIRE(curve.hasArcs());
        const auto& arc = curve.arcAt(0);
        const Vec3 v = p - arc.center();
        CHECK(std::abs(v.norm() - arc.radius()) <= 1e-9 * (1.0 + arc.radius()));
        const double angle = std::atan2(v.dot(arc.frame().y), v.dot(arc.frame().x));
        CHECK(arcSweep(arc.start(), angle) < arc.sweep());
    }
}

TEST_CASE("threePointBulge refuses points on a line, out of the plane or coincident",
          "[geom][construction]")
{
    const Vec3 n = Vec3::UnitZ();
    const Vec3 from{1.0, 1.0, 1.0};
    const Vec3 to{3.0, 1.0, 1.0};
    CHECK(fem::geom::threePointBulge(from, {2.0, 1.0, 1.0}, to, n, kTol).error() ==
          ConstructionError::Collinear);
    CHECK(fem::geom::threePointBulge(from, {5.0, 1.0, 1.0}, to, n, kTol).error() ==
          ConstructionError::Collinear);
    CHECK(fem::geom::threePointBulge(from, {2.0, 2.0, 1.0 + 2.0 * kTol}, to, n, kTol).error() ==
          ConstructionError::OutOfPlane);
    CHECK(fem::geom::threePointBulge(from, {2.0, 2.0, 1.0}, {3.0, 1.0, 2.0}, n, kTol).error() ==
          ConstructionError::OutOfPlane);
    CHECK(fem::geom::threePointBulge(from, from, to, n, kTol).error() ==
          ConstructionError::Coincident);
    CHECK(fem::geom::threePointBulge(from, to, to, n, kTol).error() ==
          ConstructionError::Coincident);
    CHECK(fem::geom::threePointBulge(from, {2.0, 2.0, 1.0}, from, n, kTol).error() ==
          ConstructionError::Coincident);
}

// Feature 016, T16 (design §5.4; REQ-016-03, 06, 10): the splines through
// points and by control points.

namespace {

using fem::geom::NurbsCurve;
using fem::geom::SplineEntity;

NurbsCurve curveOfSpline(const SplineEntity& s)
{
    return {s.degree, s.controlPoints, s.knots, s.weights, s.closed};
}

// The chord-length parameters of the points, in [0, 1] (closed: with the
// chord back to the first, the last parameter 1 being the first point).
std::vector<double> chordParameters(const std::vector<Vec3>& q, bool closed)
{
    const std::size_t n = q.size();
    const std::size_t chords = closed ? n : n - 1;
    std::vector<double> t(chords + 1, 0.0);
    for (std::size_t k = 0; k < chords; ++k) {
        t[k + 1] = t[k] + (q[(k + 1) % n] - q[k]).norm();
    }
    for (double& x : t) {
        x /= t.back();
    }
    return t;
}

// Points in the plane z = offset, scattered around a loop so that
// consecutive ones are apart.
std::vector<Vec3> loopPoints(std::mt19937& random, std::size_t n, double offset, double size)
{
    std::uniform_real_distribution<double> jitter(0.5, 1.5);
    std::vector<Vec3> out;
    for (std::size_t k = 0; k < n; ++k) {
        const double angle =
            2.0 * kPi * (static_cast<double>(k) + 0.3 * jitter(random)) / static_cast<double>(n);
        const double r = size * jitter(random);
        out.emplace_back(offset + r * std::cos(angle), offset + r * std::sin(angle), offset);
    }
    return out;
}

} // namespace

TEST_CASE("splineThroughPoints open passes through its points, degree min(3, n - 1)",
          "[geom][construction]")
{
    std::mt19937 random(16016);
    const std::size_t n = GENERATE(2U, 3U, 4U, 5U, 10U, 50U);
    const double offset = GENERATE(0.0, 1e6);
    const double size = GENERATE(1e-3, 1.0, 1e3);
    const std::vector<Vec3> q = loopPoints(random, n, offset, size);
    const auto spline = fem::geom::splineThroughPoints(q, false, kTol * size);
    REQUIRE(spline.has_value());
    CHECK(spline->degree == std::min<int>(3, static_cast<int>(n) - 1));
    CHECK_FALSE(spline->closed);
    CHECK(spline->weights.empty());
    CHECK(spline->fitPoints == q);
    REQUIRE(spline->controlPoints.size() == n);
    REQUIRE(spline->knots.size() == n + static_cast<std::size_t>(spline->degree) + 1);
    // Clamped at 0 and 1, the inner knots in order.
    const auto p = static_cast<std::size_t>(spline->degree);
    for (std::size_t i = 0; i <= p; ++i) {
        CHECK(spline->knots[i] == 0.0);
        CHECK(spline->knots[spline->knots.size() - 1 - i] == 1.0);
    }
    CHECK(std::ranges::is_sorted(spline->knots));
    CHECK(spline->controlPoints.front() == q.front());
    CHECK(spline->controlPoints.back() == q.back());

    const NurbsCurve curve = curveOfSpline(*spline);
    const std::vector<double> t = chordParameters(q, false);
    const double scale = 1e2 * (offset + size); // 1e-10 relative
    for (std::size_t k = 0; k < n; ++k) {
        CHECK(near(curve.point(t[k]), q[k], scale));
    }
}

TEST_CASE("splineThroughPoints with two points is the line", "[geom][construction]")
{
    const Vec3 a{1.0, 2.0, 3.0};
    const Vec3 b{4.0, -2.0, 3.0};
    const std::vector<Vec3> q{a, b};
    const auto line = fem::geom::splineThroughPoints(q, false, kTol);
    REQUIRE(line.has_value());
    CHECK(line->degree == 1);
    CHECK(line->controlPoints == q);
    CHECK(line->knots == std::vector<double>{0.0, 0.0, 1.0, 1.0});
}

TEST_CASE("splineThroughPoints closed is periodic, C2 at its seam, through its points",
          "[geom][construction]")
{
    std::mt19937 random(16161);
    const std::size_t n = GENERATE(3U, 4U, 7U, 30U);
    const double offset = GENERATE(0.0, 1e6);
    const double size = GENERATE(1e-3, 1.0, 1e3);
    const std::vector<Vec3> q = loopPoints(random, n, offset, size);
    const auto spline = fem::geom::splineThroughPoints(q, true, kTol * size);
    REQUIRE(spline.has_value());
    CHECK(spline->degree == 3);
    CHECK(spline->closed);
    CHECK(spline->fitPoints == q);
    REQUIRE(spline->controlPoints.size() == n + 3);
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK(spline->controlPoints[n + i] == spline->controlPoints[i]);
    }
    REQUIRE(spline->knots.size() == n + 7);

    const NurbsCurve curve = curveOfSpline(*spline);
    CHECK(curve.closed());
    CHECK(curve.domain().t0 == 0.0);
    CHECK(curve.domain().t1 == 1.0);
    const std::vector<double> t = chordParameters(q, true);
    const double scale = 1e2 * (offset + size);
    for (std::size_t k = 0; k < n; ++k) {
        CHECK(near(curve.point(t[k]), q[k], scale));
    }
    // The seam: the derivatives just inside each end agree.
    const auto start = curve.derivatives(0.0);
    const auto end = curve.derivatives(1.0 - 1e-15);
    CHECK((start.first - end.first).norm() <= 1e-7 * start.first.norm());
    CHECK((start.second - end.second).norm() <= 1e-6 * (start.second.norm() + start.first.norm()));
}

TEST_CASE("splineThroughPoints keeps the points in the plane of the first", "[geom][construction]")
{
    const std::vector<Vec3> q{{0.0, 0.0, 2.0}, {1.0, 1.0, 5.0}, {2.0, 0.0, -1.0}, {3.0, 1.0, 9.0}};
    const auto spline = fem::geom::splineThroughPoints(q, false, kTol);
    REQUIRE(spline.has_value());
    for (const Vec3& x : spline->fitPoints) {
        CHECK(x.z() == 2.0);
    }
    for (const Vec3& x : spline->controlPoints) {
        CHECK(std::abs(x.z() - 2.0) <= 1e-12);
    }
}

TEST_CASE("splineThroughPoints refuses too few and coincident points", "[geom][construction]")
{
    const Vec3 a{0.0, 0.0, 0.0};
    const Vec3 b{1.0, 0.0, 0.0};
    const Vec3 c{1.0, 1.0, 0.0};
    const Vec3 tiny{kTol / 2.0, 0.0, 0.0};
    CHECK(fem::geom::splineThroughPoints(std::vector<Vec3>{}, false, kTol).error() ==
          ConstructionError::TooFewPoints);
    CHECK(fem::geom::splineThroughPoints(std::vector<Vec3>{a}, false, kTol).error() ==
          ConstructionError::TooFewPoints);
    CHECK(fem::geom::splineThroughPoints(std::vector<Vec3>{a, b}, true, kTol).error() ==
          ConstructionError::TooFewPoints);
    CHECK(
        fem::geom::splineThroughPoints(std::vector<Vec3>{a, b, b + tiny, c}, false, kTol).error() ==
        ConstructionError::Coincident);
    // Over each other: the same point on the plane.
    CHECK(fem::geom::splineThroughPoints(std::vector<Vec3>{a, b, b + Vec3::UnitZ()}, false, kTol)
              .error() == ConstructionError::Coincident);
    // Closed, the last on the first.
    CHECK(
        fem::geom::splineThroughPoints(std::vector<Vec3>{a, b, c, a + tiny}, true, kTol).error() ==
        ConstructionError::Coincident);
    CHECK(fem::geom::splineThroughPoints(std::vector<Vec3>{a, b, c, a + tiny}, false, kTol)
              .has_value());
}

TEST_CASE("splineControlPoints open is clamped, from the first point to the last",
          "[geom][construction]")
{
    const int degree = GENERATE(1, 2, 3, 4, 5);
    const std::vector<Vec3> cv{{0.0, 0.0, 1.0},  {1.0, 2.0, 1.0}, {3.0, 2.0, 1.0}, {4.0, 0.0, 1.0},
                               {6.0, -1.0, 1.0}, {7.0, 1.0, 1.0}, {9.0, 0.0, 1.0}};
    const auto spline = fem::geom::splineControlPoints(cv, degree, false, kTol);
    REQUIRE(spline.has_value());
    CHECK(spline->degree == degree);
    CHECK_FALSE(spline->closed);
    CHECK(spline->controlPoints == cv);
    CHECK(spline->fitPoints.empty());
    const auto p = static_cast<std::size_t>(degree);
    const std::size_t n = cv.size();
    REQUIRE(spline->knots.size() == n + p + 1);
    for (std::size_t i = 0; i < spline->knots.size(); ++i) {
        const double want =
            i <= p ? 0.0 : (i >= n ? static_cast<double>(n - p) : static_cast<double>(i - p));
        CHECK(spline->knots[i] == want);
    }
    const NurbsCurve curve = curveOfSpline(*spline);
    CHECK(near(curve.point(curve.domain().t0), cv.front(), 10.0));
    CHECK(near(curve.point(curve.domain().t1), cv.back(), 10.0));
}

TEST_CASE("splineControlPoints closed is periodic, its first points again at the end",
          "[geom][construction]")
{
    const int degree = GENERATE(1, 2, 3, 4, 5);
    std::mt19937 random(16162);
    const std::vector<Vec3> cv = loopPoints(random, 7, 50.0, 10.0);
    const auto spline = fem::geom::splineControlPoints(cv, degree, true, kTol);
    REQUIRE(spline.has_value());
    CHECK(spline->closed);
    const auto p = static_cast<std::size_t>(degree);
    REQUIRE(spline->controlPoints.size() == cv.size() + p);
    for (std::size_t i = 0; i < p; ++i) {
        CHECK(spline->controlPoints[cv.size() + i] == cv[i]);
    }
    REQUIRE(spline->knots.size() == cv.size() + 2 * p + 1);
    for (std::size_t i = 0; i < spline->knots.size(); ++i) {
        CHECK(spline->knots[i] == static_cast<double>(i));
    }
    const NurbsCurve curve = curveOfSpline(*spline);
    CHECK(curve.closed());
    const auto domain = curve.domain();
    CHECK(near(curve.point(domain.t1 - 1e-13), curve.point(domain.t0), 1e3));
    if (degree >= 2) {
        const auto start = curve.derivatives(domain.t0);
        const auto end = curve.derivatives(domain.t1 - 1e-13);
        CHECK((start.first - end.first).norm() <= 1e-9 * start.first.norm());
    }
}

TEST_CASE("splineControlPoints refuses too few, too few distinct and coincident points",
          "[geom][construction]")
{
    const Vec3 a{0.0, 0.0, 0.0};
    const Vec3 b{1.0, 0.0, 0.0};
    const Vec3 c{1.0, 1.0, 0.0};
    const Vec3 tiny{0.0, kTol / 2.0, 0.0};
    const std::vector<Vec3> three{a, b, c};
    CHECK(fem::geom::splineControlPoints(three, 3, false, kTol).error() ==
          ConstructionError::TooFewPoints);
    CHECK(fem::geom::splineControlPoints(three, 2, false, kTol).has_value());
    CHECK(fem::geom::splineControlPoints(three, 3, true, kTol).error() ==
          ConstructionError::TooFewPoints);
    // Four points, two of them the same: three distinct, too few for a
    // closed cubic; the open one may repeat a point.
    const std::vector<Vec3> repeated{a, b, b + tiny, c};
    CHECK(fem::geom::splineControlPoints(repeated, 3, true, kTol).error() ==
          ConstructionError::TooFewPoints);
    CHECK(fem::geom::splineControlPoints(repeated, 3, false, kTol).has_value());
    const std::vector<Vec3> same{a, a + tiny, a - tiny, a + Vec3::UnitZ()};
    CHECK(fem::geom::splineControlPoints(same, 3, false, kTol).error() ==
          ConstructionError::Coincident);
    CHECK_THROWS_AS(fem::geom::splineControlPoints(repeated, 0, false, kTol),
                    std::invalid_argument);
    CHECK_THROWS_AS(fem::geom::splineControlPoints(repeated, 6, false, kTol),
                    std::invalid_argument);
}
