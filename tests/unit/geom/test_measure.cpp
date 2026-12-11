// Feature 018, T06 (REQ-018-01 to 04, NFR-018-01; design §4.4, §5.6): the
// measurements against the closed formulas.

#include <fem/geom/measure.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <numbers>
#include <vector>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using fem::geom::Entity;
using fem::geom::MeasureError;
using fem::geom::Vec3;

namespace {

constexpr double kPi = std::numbers::pi;

Entity entity(fem::geom::EntityShape shape)
{
    return {.id = fem::geom::EntityId{1}, .shape = std::move(shape)};
}

// A tilted frame, far from the origin when `far`.
struct Frame
{
    Vec3 origin;
    Vec3 x;
    Vec3 y;
    [[nodiscard]] Vec3 at(double u, double v) const { return origin + u * x + v * y; }
};

Frame tilted(double far)
{
    const Vec3 x = Vec3(1, 2, 2).normalized();
    const Vec3 y = x.cross(Vec3(0, 0, 1)).normalized();
    return {.origin = Vec3(far, -far, far / 2), .x = x, .y = y};
}

} // namespace

TEST_CASE("the distance, its increments and its angles", "[geom][measure]")
{
    const auto r = fem::geom::distanceBetween(Vec3(1, 2, 3), Vec3(-2, -2, 15));
    CHECK_THAT(r.distance, WithinRel(13.0, 1e-12));
    CHECK(r.dx == -3.0);
    CHECK(r.dy == -4.0);
    CHECK(r.dz == 12.0);
    CHECK_THAT(r.angleInXY, WithinRel(kPi + std::atan2(4.0, 3.0), 1e-12));
    CHECK_THAT(r.angleFromXY, WithinRel(std::atan2(12.0, 5.0), 1e-12));
    // Straight along -y: 270 degrees; along +x: 0.
    CHECK_THAT(fem::geom::distanceBetween(Vec3(0, 0, 0), Vec3(0, -1, 0)).angleInXY,
               WithinRel(1.5 * kPi, 1e-12));
    CHECK(fem::geom::distanceBetween(Vec3(0, 0, 0), Vec3(1, 0, 0)).angleInXY == 0.0);
}

TEST_CASE("the area and perimeter of a polygon of points", "[geom][measure]")
{
    for (const double far : {0.0, 1e6}) {
        INFO("far " << far);
        const Frame f = tilted(far);
        // A concave L of area 3 and perimeter 8.
        const std::vector<Vec3> l{f.at(0, 0), f.at(2, 0), f.at(2, 1),
                                  f.at(1, 1), f.at(1, 2), f.at(0, 2)};
        const auto r = fem::geom::areaOf(l);
        REQUIRE(r.has_value());
        const double tol = far > 0.0 ? 1e-9 * far : 1e-12;
        CHECK_THAT(r->area, WithinAbs(3.0, tol));
        CHECK_THAT(r->perimeter, WithinAbs(8.0, tol));
        CHECK_FALSE(r->closedByChord);
    }
    // Not planar; too few; on a line.
    const std::vector<Vec3> skew{Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0.1)};
    CHECK(fem::geom::areaOf(skew).error() == MeasureError::NotPlanar);
    const std::vector<Vec3> two{Vec3(0, 0, 0), Vec3(1, 0, 0)};
    CHECK(fem::geom::areaOf(two).error() == MeasureError::NoArea);
    const std::vector<Vec3> line{Vec3(0, 0, 0), Vec3(1, 1, 1), Vec3(3, 3, 3)};
    CHECK(fem::geom::areaOf(line).error() == MeasureError::NoArea);
}

TEST_CASE("the area of the curved entities", "[geom][measure]")
{
    const Vec3 n = Vec3(1, 1, 1).normalized();
    const auto circle = fem::geom::areaOf(
        entity(fem::geom::CircleEntity{.center = Vec3(1e6, 0, 0), .radius = 3, .normal = n}));
    REQUIRE(circle.has_value());
    CHECK_THAT(circle->area, WithinRel(9.0 * kPi, 1e-12));
    CHECK_THAT(circle->perimeter, WithinRel(6.0 * kPi, 1e-12));

    // A quarter arc of radius 2, closed by the chord: pi - 2.
    const auto arc = fem::geom::areaOf(entity(
        fem::geom::ArcEntity{.radius = 2, .normal = n, .startAngle = 0, .endAngle = kPi / 2}));
    REQUIRE(arc.has_value());
    CHECK_THAT(arc->area, WithinRel(kPi - 2.0, 1e-12));
    CHECK_THAT(arc->perimeter, WithinRel(kPi + 2.0 * std::sqrt(2.0), 1e-12));
    CHECK(arc->closedByChord);

    // Ellipse 3 x 2: 6 pi; its half: 3 pi.
    const auto ellipse = fem::geom::areaOf(entity(fem::geom::EllipseEntity{
        .center = Vec3(0, 0, 1e6), .majorAxis = Vec3(3, 0, 0), .ratio = 2.0 / 3.0}));
    REQUIRE(ellipse.has_value());
    CHECK_THAT(ellipse->area, WithinRel(6.0 * kPi, 1e-12));
    CHECK_FALSE(ellipse->closedByChord);
    const auto half = fem::geom::areaOf(entity(fem::geom::EllipseEntity{
        .majorAxis = Vec3(3, 0, 0), .ratio = 2.0 / 3.0, .startParameter = 0, .endParameter = kPi}));
    REQUIRE(half.has_value());
    CHECK_THAT(half->area, WithinRel(3.0 * kPi, 1e-12));
    CHECK_THAT(half->perimeter - 6.0, WithinRel(ellipse->perimeter / 2.0, 1e-9));
    CHECK(half->closedByChord);

    // Not areas.
    CHECK(fem::geom::areaOf(entity(fem::geom::LineEntity{})).error() == MeasureError::NotACurve);
    CHECK(fem::geom::areaOf(entity(fem::geom::PointEntity{})).error() == MeasureError::NotACurve);
}

TEST_CASE("the area of a polyline with arcs of both signs", "[geom][measure]")
{
    const Frame f = tilted(1e6);
    const Vec3 n = f.x.cross(f.y);
    const std::vector<Vec3> square{f.at(0, 0), f.at(2, 0), f.at(2, 2), f.at(0, 2)};
    // A half circle of radius 1 out of the first side, and one into the
    // third.
    const fem::geom::PolylineEntity out{
        .vertices = square, .closed = true, .bulges = {1, 0, 0, 0}, .normal = n};
    const auto a = fem::geom::areaOf(entity(out));
    REQUIRE(a.has_value());
    CHECK_THAT(a->area, WithinAbs(4.0 + kPi / 2.0, 1e-9 * 4e6));
    CHECK_THAT(a->perimeter, WithinAbs(6.0 + kPi, 1e-9 * 4e6));
    const fem::geom::PolylineEntity in{
        .vertices = square, .closed = true, .bulges = {0, 0, -1, 0}, .normal = n};
    CHECK_THAT(fem::geom::areaOf(entity(in))->area, WithinAbs(4.0 - kPi / 2.0, 1e-9 * 4e6));
    // The same clockwise (the normal turned over): the same area.
    const fem::geom::PolylineEntity flipped{
        .vertices = square, .closed = true, .bulges = {1, 0, 0, 0}, .normal = -n};
    CHECK_THAT(fem::geom::areaOf(entity(flipped))->area, WithinAbs(4.0 - kPi / 2.0, 1e-9 * 4e6));
    // Open: closed by the chord, with the warning.
    const fem::geom::PolylineEntity open{.vertices = {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 2, 0)},
                                         .closed = false};
    const auto o = fem::geom::areaOf(entity(open));
    REQUIRE(o.has_value());
    CHECK_THAT(o->area, WithinRel(2.0, 1e-12));
    CHECK_THAT(o->perimeter, WithinRel(4.0 + 2.0 * std::sqrt(2.0), 1e-12));
    CHECK(o->closedByChord);
    // Not planar.
    const fem::geom::PolylineEntity skew{.vertices = {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 2, 1)},
                                         .closed = true};
    CHECK(fem::geom::areaOf(entity(skew)).error() == MeasureError::NotPlanar);
}

TEST_CASE("the area of a spline circle", "[geom][measure]")
{
    // The rational quadratic circle of radius 2 (nine points), by Green.
    const double w = std::sqrt(0.5);
    const double r = 2.0;
    fem::geom::SplineEntity circle{.degree = 2,
                                   .controlPoints = {Vec3(r, 0, 0), Vec3(r, r, 0), Vec3(0, r, 0),
                                                     Vec3(-r, r, 0), Vec3(-r, 0, 0),
                                                     Vec3(-r, -r, 0), Vec3(0, -r, 0),
                                                     Vec3(r, -r, 0), Vec3(r, 0, 0)},
                                   .knots = {0, 0, 0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1, 1, 1},
                                   .weights = {1, w, 1, w, 1, w, 1, w, 1}};
    const auto a = fem::geom::areaOf(entity(circle));
    REQUIRE(a.has_value());
    CHECK_THAT(a->area, WithinRel(kPi * r * r, 1e-9));
    CHECK_THAT(a->perimeter, WithinRel(2.0 * kPi * r, 1e-9));
    // Not planar.
    circle.controlPoints[2].z() = 1.0;
    CHECK(fem::geom::areaOf(entity(circle)).error() == MeasureError::NotPlanar);
}

TEST_CASE("the angles of two lines, an arc and three points", "[geom][measure]")
{
    const Entity x = entity(fem::geom::LineEntity{.start = Vec3(-5, 0, 0), .end = Vec3(5, 0, 0)});
    const Entity diagonal =
        entity(fem::geom::LineEntity{.start = Vec3(1, 1, 0), .end = Vec3(3, 3, 0)});
    // The sector of `near`.
    CHECK_THAT(*fem::geom::angleBetween(x, diagonal, Vec3(2, 0.5, 0)), WithinRel(kPi / 4, 1e-12));
    CHECK_THAT(*fem::geom::angleBetween(x, diagonal, Vec3(-2, 0.5, 0)),
               WithinRel(3 * kPi / 4, 1e-12));
    CHECK_THAT(*fem::geom::angleBetween(x, diagonal, Vec3(-2, -0.5, 0)), WithinRel(kPi / 4, 1e-12));
    const Entity parallel =
        entity(fem::geom::LineEntity{.start = Vec3(0, 1, 0), .end = Vec3(1, 1, 0)});
    CHECK(fem::geom::angleBetween(x, parallel, Vec3(0, 0.5, 0)).error() == MeasureError::Parallel);
    CHECK(fem::geom::angleBetween(x, entity(fem::geom::CircleEntity{}), Vec3::Zero()).error() ==
          MeasureError::NotACurve);

    CHECK_THAT(*fem::geom::angleOf(entity(
                   fem::geom::ArcEntity{.radius = 1, .startAngle = kPi / 6, .endAngle = kPi})),
               WithinRel(5 * kPi / 6, 1e-12));
    CHECK(fem::geom::angleOf(x).error() == MeasureError::NotACurve);

    CHECK_THAT(*fem::geom::angleAt(Vec3(1e6, 1e6, 0), Vec3(1e6 + 1, 1e6, 0), Vec3(1e6, 1e6 + 1, 0)),
               WithinRel(kPi / 2, 1e-12));
    CHECK(fem::geom::angleAt(Vec3::Zero(), Vec3::Zero(), Vec3(1, 0, 0)).error() ==
          MeasureError::NoArea);
}

TEST_CASE("the radius of a circle, an arc and an arc piece", "[geom][measure]")
{
    CHECK(*fem::geom::radiusAt(entity(fem::geom::CircleEntity{.radius = 4}), Vec3::Zero()) == 4.0);
    CHECK(*fem::geom::radiusAt(entity(fem::geom::ArcEntity{.radius = 3}), Vec3::Zero()) == 3.0);
    // A half circle of radius 1 between (0, 0) and (2, 0), then a straight
    // piece to (2, 3).
    const Entity polyline = entity(fem::geom::PolylineEntity{
        .vertices = {Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 3, 0)}, .bulges = {1, 0}});
    CHECK_THAT(*fem::geom::radiusAt(polyline, Vec3(1, -1, 0)), WithinRel(1.0, 1e-12));
    CHECK(fem::geom::radiusAt(polyline, Vec3(2, 2, 0)).error() == MeasureError::NotACurve);
    CHECK(fem::geom::radiusAt(entity(fem::geom::LineEntity{}), Vec3::Zero()).error() ==
          MeasureError::NotACurve);
}
