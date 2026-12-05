#include "test_curves.hpp"

#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>

// Feature 016, T07 (design §4, §5.2; REQ-016-01, 05, NFR-016-03): the
// circle and the arc as a curve, against their formulas, with normals +Z
// and tilted, moved to 1e6 and scaled. T08 (design §5.3): the exact paths
// of the arcs, against the formulas and the general paths of the 015.

namespace {

using fem::geom::ArcCurve;
using fem::geom::ArcEntity;
using fem::geom::arcSweep;
using fem::geom::Box;
using fem::geom::CircleEntity;
using fem::geom::Curve;
using fem::geom::CurveKind;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::planeFrame;
using fem::geom::PlaneFrame;
using fem::geom::Vec3;
using fem::geom::test::Moved;

constexpr double kPi = std::numbers::pi;

// A placement of the tests: where, how big, which plane.
struct Placement
{
    Vec3 center;
    double radius = 1.0;
    Vec3 normal;
};

// The formula, relative to the center: r (cos t x + sin t y).
Vec3 offset(const Placement& p, double t)
{
    const PlaneFrame f = planeFrame(p.normal);
    return p.radius * (std::cos(t) * f.x + std::sin(t) * f.y);
}

bool near(const Vec3& a, const Vec3& b, double tolerance)
{
    return (a - b).norm() <= tolerance;
}

// The error of a point: 1e-12 of the radius, plus the rounding of its
// coordinates far from the origin (the arithmetic itself is relative to the
// center, so the error does not grow with the distance otherwise).
double slack(const Placement& p)
{
    return 1e-12 * p.radius + 1e-15 * p.center.norm();
}

bool inside(const Box& box, const Vec3& p, double slack)
{
    return (box.min.array() - slack <= p.array()).all() &&
           (p.array() <= box.max.array() + slack).all();
}

Placement placement()
{
    const Vec3 tilted = Vec3(0.3, -0.5, 0.8).normalized();
    return GENERATE_COPY(
        Placement{.center = Vec3(1.0, -2.0, 0.5), .radius = 3.0, .normal = Vec3::UnitZ()},
        Placement{.center = Vec3(0.0, 0.0, 0.0), .radius = 2.0, .normal = tilted},
        Placement{.center = Vec3(1e6, -1e6, 1e6), .radius = 3.0, .normal = tilted},
        Placement{.center = Vec3(1e6, 2e6, 0.0), .radius = 1e-3, .normal = -Vec3::UnitZ()},
        Placement{.center = Vec3(-5.0, 4.0, 1.0), .radius = 1e3, .normal = Vec3::UnitX()});
}

Entity entityOf(fem::geom::EntityShape shape)
{
    return {.id = EntityId{3}, .shape = std::move(shape)};
}

} // namespace

TEST_CASE("an arc is its formula in the axes of its plane", "[geom][arc_curve]")
{
    const Placement p = placement();
    INFO("center " << p.center.transpose() << ", radius " << p.radius);
    const ArcCurve arc(p.center, p.radius, p.normal, 0.5, 2.0);
    CHECK(arc.kind() == CurveKind::Arc);
    CHECK(arc.domain().t0 == 0.5);
    CHECK(arc.domain().t1 == 2.5);
    CHECK_FALSE(arc.closed());
    CHECK(arc.center() == p.center);
    CHECK(arc.radius() == p.radius);
    CHECK(arc.sweep() == 2.0);
    CHECK(arc.frame().z == planeFrame(p.normal).z);
    CHECK(arc.breaks() == std::vector<double>{0.5, 2.5});

    for (int i = 0; i <= 40; ++i) {
        const double t = 0.5 + 2.0 * i / 40.0;
        INFO("t = " << t);
        const auto d = arc.derivatives(t);
        CHECK(d.point == arc.point(t));
        CHECK(near(d.point - p.center, offset(p, t), slack(p)));
        const PlaneFrame f = planeFrame(p.normal);
        const Vec3 first = p.radius * (-std::sin(t) * f.x + std::cos(t) * f.y);
        CHECK(near(d.first, first, 1e-12 * p.radius));
        CHECK(near(d.second, -offset(p, t), 1e-12 * p.radius));
        // In the plane, at the radius, the tangent counterclockwise about
        // the normal.
        const Vec3 radial = d.point - p.center;
        CHECK(std::abs(radial.dot(f.z)) <= slack(p));
        CHECK(std::abs(radial.norm() - p.radius) <= slack(p));
        CHECK(radial.cross(d.first).dot(f.z) > 0.0);
    }
    // Clamped to the domain.
    CHECK(arc.point(-3.0) == arc.point(0.5));
    CHECK(arc.point(9.0) == arc.point(2.5));
}

TEST_CASE("a circle is closed over [0, 2 pi] and ends where it starts", "[geom][arc_curve]")
{
    const Placement p = placement();
    const Entity entity =
        entityOf(CircleEntity{.center = p.center, .radius = p.radius, .normal = p.normal});
    const std::unique_ptr<Curve> curve = fem::geom::curveOf(entity);
    REQUIRE(curve != nullptr);
    REQUIRE(curve->kind() == CurveKind::Arc);
    const auto& circle = static_cast<const ArcCurve&>(*curve);
    CHECK(circle.closed());
    CHECK(circle.domain().t0 == 0.0);
    CHECK(circle.domain().t1 == 2.0 * kPi);
    CHECK(circle.point(2.0 * kPi) == circle.point(0.0));
    // The start is on the x axis of the plane (REQ-016-33).
    CHECK(near(circle.point(0.0) - p.center, p.radius * planeFrame(p.normal).x, slack(p)));
}

TEST_CASE("the curve of an arc entity goes counterclockwise from start to end", "[geom][arc_curve]")
{
    const Placement p = placement();
    struct Case
    {
        double start;
        double end;
        double sweep;
    };
    const Case c = GENERATE(Case{.start = 0.0, .end = kPi / 2, .sweep = kPi / 2},
                            Case{.start = 3.0 * kPi / 2, .end = kPi / 2, .sweep = kPi},
                            Case{.start = -1.0, .end = 1.0, .sweep = 2.0},
                            Case{.start = 1.0, .end = 1.0 + 4.0 * kPi + 0.25, .sweep = 0.25});
    INFO("from " << c.start << " to " << c.end);
    const Entity entity = entityOf(ArcEntity{.center = p.center,
                                             .radius = p.radius,
                                             .normal = p.normal,
                                             .startAngle = c.start,
                                             .endAngle = c.end});
    const std::unique_ptr<Curve> curve = fem::geom::curveOf(entity);
    REQUIRE(curve != nullptr);
    const auto& arc = static_cast<const ArcCurve&>(*curve);
    CHECK(std::abs(arc.sweep() - c.sweep) <= 1e-14);
    CHECK(arc.domain().t0 == c.start);
    CHECK_FALSE(arc.closed());
    // The ends are the points at the angles of the entity.
    CHECK(near(arc.point(arc.domain().t0) - p.center, offset(p, c.start), slack(p)));
    // The end angle is the start plus the sweep, rounded once more.
    CHECK(near(arc.point(arc.domain().t1) - p.center, offset(p, c.end), 10.0 * slack(p)));
}

TEST_CASE("the sweep of a DXF arc is in (0, 2 pi]", "[geom][arc_curve]")
{
    CHECK(arcSweep(0.0, 1.0) == 1.0);
    CHECK(std::abs(arcSweep(1.0, 0.0) - (2.0 * kPi - 1.0)) <= 1e-15);
    CHECK(arcSweep(2.0, 2.0) == 2.0 * kPi);
    CHECK(arcSweep(0.0, 2.0 * kPi) == 2.0 * kPi);
    CHECK(std::abs(arcSweep(-kPi, kPi / 2) - 3.0 * kPi / 2) <= 1e-15);
}

TEST_CASE("the box of an arc is the tightest", "[geom][arc_curve]")
{
    const Placement p = placement();
    const double start = GENERATE(0.0, 0.3, 2.0, -2.5, 5.9);
    const double sweep = GENERATE(0.2, 1.0, kPi, 4.0, 2.0 * kPi);
    INFO("start " << start << ", sweep " << sweep);
    const ArcCurve arc(p.center, p.radius, p.normal, start, sweep);
    const Box box = arc.box();

    // Every point inside, and the extremes of a fine sampling at the box.
    constexpr double kInfinity = std::numeric_limits<double>::infinity();
    Vec3 low = Vec3::Constant(kInfinity);
    Vec3 high = Vec3::Constant(-kInfinity);
    constexpr int kSamples = 20000;
    for (int i = 0; i <= kSamples; ++i) {
        const Vec3 q = arc.point(start + sweep * i / kSamples) - p.center;
        low = low.cwiseMin(q);
        high = high.cwiseMax(q);
        CHECK(inside(box, q + p.center, slack(p)));
    }
    // The sampling misses an extreme by at most r (1 - cos(step / 2)).
    const double step = sweep / kSamples;
    const double miss = p.radius * (1.0 - std::cos(step / 2.0)) + slack(p);
    CHECK(((box.min - p.center) - low).cwiseAbs().maxCoeff() <= miss);
    CHECK(((box.max - p.center) - high).cwiseAbs().maxCoeff() <= miss);
}

TEST_CASE("the box of a circle in the XY plane", "[geom][arc_curve]")
{
    const ArcCurve circle(Vec3(1.0, 2.0, 3.0), 2.0, Vec3::UnitZ(), 0.0, 2.0 * kPi);
    const Box box = circle.box();
    CHECK(box.min == Vec3(-1.0, 0.0, 3.0));
    CHECK(box.max == Vec3(3.0, 4.0, 3.0));
    // A quarter from 0: from (r, 0) to (0, r).
    const ArcCurve quarter(Vec3::Zero(), 1.0, Vec3::UnitZ(), 0.0, kPi / 2);
    // The x of the end (0, r) is cos(pi / 2), not quite 0.
    CHECK(quarter.box().min.cwiseAbs().maxCoeff() <= 1e-16);
    CHECK(quarter.box().max == Vec3(1.0, 1.0, 0.0));
}

TEST_CASE("a piece of an arc is the same arc on [a, b]", "[geom][arc_curve]")
{
    const Placement p = placement();
    const ArcCurve circle(p.center, p.radius, p.normal, 0.0, 2.0 * kPi);
    const auto [a, b] =
        GENERATE(std::pair{0.0, 1.0}, std::pair{1.5, 6.0}, std::pair{0.0, 2.0 * kPi});
    const std::unique_ptr<Curve> piece = circle.piece(a, b);
    REQUIRE(piece->kind() == CurveKind::Arc);
    CHECK(piece->domain().t0 == a);
    CHECK(piece->domain().t1 == b);
    CHECK(piece->closed() == (b - a == 2.0 * kPi));
    for (int i = 0; i <= 20; ++i) {
        const double t = a + (b - a) * i / 20.0;
        INFO("t = " << t);
        CHECK(piece->point(t) == circle.point(t));
        CHECK(piece->derivatives(t).first == circle.derivatives(t).first);
    }
    CHECK(piece->point(a - 1.0) == piece->point(a));
    CHECK_THROWS_AS(circle.piece(-0.1, 1.0), std::invalid_argument);
    CHECK_THROWS_AS(circle.piece(1.0, 1.0), std::invalid_argument);
    CHECK_THROWS_AS(circle.piece(1.0, 7.0), std::invalid_argument);
}

TEST_CASE("an arc without radius, sweep or normal is refused", "[geom][arc_curve]")
{
    CHECK_THROWS_AS(ArcCurve(Vec3::Zero(), 0.0, Vec3::UnitZ(), 0.0, 1.0), std::invalid_argument);
    CHECK_THROWS_AS(ArcCurve(Vec3::Zero(), -1.0, Vec3::UnitZ(), 0.0, 1.0), std::invalid_argument);
    CHECK_THROWS_AS(ArcCurve(Vec3::Zero(), 1.0, Vec3::UnitZ(), 0.0, 0.0), std::invalid_argument);
    CHECK_THROWS_AS(ArcCurve(Vec3::Zero(), 1.0, Vec3::UnitZ(), 0.0, 7.0), std::invalid_argument);
    CHECK_THROWS_AS(ArcCurve(Vec3::Zero(), 1.0, Vec3::Zero(), 0.0, 1.0), std::invalid_argument);
    CHECK_THROWS_AS(
        ArcCurve(Vec3::Zero(), 1.0, Vec3::UnitZ(), std::numeric_limits<double>::quiet_NaN(), 1.0),
        std::invalid_argument);
}

namespace {

// The same arc through the general paths of the 015 (CurveKind::Other).
Moved general(const ArcCurve& arc)
{
    return {std::make_shared<ArcCurve>(arc), Vec3::Zero(), 1.0};
}

} // namespace

TEST_CASE("the length of an arc is r times its angle", "[geom][arc_curve]")
{
    const Placement p = placement();
    const ArcCurve arc(p.center, p.radius, p.normal, -0.7, 4.5);
    CHECK(fem::geom::length(arc) == p.radius * 4.5);
    CHECK(fem::geom::length(arc, 0.0, 1.0) == p.radius * 1.0);
    CHECK(fem::geom::length(arc, 1.0, 0.0) == p.radius * 1.0);
    CHECK(fem::geom::length(arc, -9.0, 9.0) == p.radius * 4.5); // clamped
    // The general path agrees within its 1e-10.
    const Moved other = general(arc);
    CHECK(std::abs(fem::geom::length(other) - fem::geom::length(arc)) <= 1e-10 * p.radius * 4.5);
    CHECK(std::abs(fem::geom::length(other, 0.3, 2.9) - p.radius * 2.6) <= 1e-10 * p.radius);
}

TEST_CASE("the parameter of an arc at a length is a + s / r", "[geom][arc_curve]")
{
    const Placement p = placement();
    const ArcCurve arc(p.center, p.radius, p.normal, 1.0, 3.0);
    const Moved other = general(arc);
    for (const double fraction : {0.0, 0.1, 0.5, 0.99}) {
        const double s = fraction * 2.0 * p.radius;
        INFO("s = " << s);
        const double t = fem::geom::parameterAtLength(arc, 1.5, s);
        CHECK(t == 1.5 + s / p.radius);
        CHECK(std::abs(fem::geom::parameterAtLength(other, 1.5, s) - t) <= 1e-9);
        CHECK(std::abs(fem::geom::length(arc, 1.5, t) - s) <= 1e-14 * p.radius);
    }
    CHECK(fem::geom::parameterAtLength(arc, 1.5, 10.0 * p.radius) == 4.0);
    CHECK(fem::geom::parameterAtLength(arc, 1.5, -1.0) == 1.5);
}

TEST_CASE("an arc is divided by fractions of its angle", "[geom][arc_curve]")
{
    const Placement p = placement();
    const ArcCurve arc(p.center, p.radius, p.normal, 0.25, 5.0);
    const std::vector<double> fractions =
        fem::geom::gradedFractions(6, 3.0, fem::geom::Grading::TowardBoth);
    const std::vector<double> t = fem::geom::divide(arc, 4.0, 1.0, fractions);
    REQUIRE(t.size() == fractions.size());
    CHECK(t.front() == 1.0);
    CHECK(t.back() == 4.0);
    for (std::size_t k = 0; k < t.size(); ++k) {
        CHECK(t[k] == std::min(1.0 + fractions[k] * 3.0, 4.0));
    }
    // The general path, by length, agrees.
    const std::vector<double> byLength = fem::geom::divide(general(arc), 1.0, 4.0, fractions);
    for (std::size_t k = 0; k < t.size(); ++k) {
        CHECK(std::abs(byLength[k] - t[k]) <= 1e-9);
    }
}

TEST_CASE("an arc is approximated in equal angular steps within the sag", "[geom][arc_curve]")
{
    const Placement p = placement();
    const double sweep = GENERATE(0.1, 1.0, 2.0 * kPi);
    const double relativeSag = GENERATE(1e-1, 1e-3, 1e-6, 2.0);
    INFO("sweep " << sweep << ", sag " << relativeSag << " r");
    const ArcCurve arc(p.center, p.radius, p.normal, 0.5, sweep);
    const double sag = relativeSag * p.radius;
    const std::vector<double> t = fem::geom::tessellate(arc, sag);
    REQUIRE(t.size() >= 2);
    CHECK(t.front() == 0.5);
    CHECK(t.back() == 0.5 + sweep);
    const double step = (t.back() - t.front()) / static_cast<double>(t.size() - 1);
    CHECK(step <= kPi / 4.0 + 1e-15);
    // Within the sag: r (1 - cos(step / 2)).
    CHECK(p.radius * (1.0 - std::cos(step / 2.0)) <= sag * (1.0 + 1e-9));
    // The fewest steps: one less would not do (unless at the pi / 4 limit).
    if (t.size() > 2) {
        const double coarser = sweep / static_cast<double>(t.size() - 2);
        CHECK((coarser > kPi / 4.0 || p.radius * (1.0 - std::cos(coarser / 2.0)) > sag));
    }
    for (std::size_t k = 1; k < t.size(); ++k) {
        CHECK(std::abs((t[k] - t[k - 1]) - step) <= 1e-12);
    }
}

TEST_CASE("the closest point of an arc, against the formula and the general path",
          "[geom][arc_curve]")
{
    const Placement p = placement();
    const ArcCurve arc(p.center, p.radius, p.normal, 0.5, 3.0);
    const PlaneFrame f = planeFrame(p.normal);
    // The tolerance of a drawing of the size of the arc.
    const double tolerance = 1e-9 * std::max(1.0, 2.0 * p.radius);
    const auto at = [&](double angle, double distance, double height) {
        return p.center + distance * (std::cos(angle) * f.x + std::sin(angle) * f.y) + height * f.z;
    };

    SECTION("inside the angle of the arc: the radial projection")
    {
        for (const double angle : {0.6, 1.5, 3.4}) {
            for (const double distance : {0.2, 1.0, 3.0}) {
                const Vec3 q = at(angle, distance * p.radius, 0.7 * p.radius);
                const auto found = fem::geom::closestPoint(arc, q, tolerance);
                INFO("angle " << angle << ", distance " << distance);
                // The rounding of q far from the origin, as an angle.
                CHECK(std::abs(found.t - angle) <= 1e-12 + 2.0 * slack(p) / (distance * p.radius));
                CHECK(near(found.point, at(angle, p.radius, 0.0), slack(p)));
                const double expected = std::hypot((distance - 1.0) * p.radius, 0.7 * p.radius);
                CHECK(std::abs(found.distance - expected) <= slack(p));
                const auto other = fem::geom::closestPoint(general(arc), q, tolerance);
                CHECK(std::abs(other.distance - found.distance) <= 1e-9 * p.radius + slack(p));
            }
        }
    }
    SECTION("outside the angle: the nearer end")
    {
        const auto nearStart =
            fem::geom::closestPoint(arc, at(0.2, 2.0 * p.radius, 0.0), tolerance);
        CHECK(nearStart.t == 0.5);
        const auto nearEnd = fem::geom::closestPoint(arc, at(3.9, 2.0 * p.radius, 0.0), tolerance);
        CHECK(nearEnd.t == 3.5);
    }
    SECTION("as far from both ends: the start")
    {
        // Opposite the middle of the arc, 2 + 1.5 + pi.
        const auto tie =
            fem::geom::closestPoint(arc, at(2.0 + kPi, 0.5 * p.radius, 0.0), tolerance);
        CHECK(tie.t == 0.5);
    }
    SECTION("on the axis every point is as far: the start")
    {
        const auto axis = fem::geom::closestPoint(arc, at(0.0, 0.0, 3.0 * p.radius), tolerance);
        CHECK(axis.t == 0.5);
        CHECK(std::abs(axis.distance - std::hypot(p.radius, 3.0 * p.radius)) <= slack(p));
    }
    SECTION("a circle: any angle, the turns aside")
    {
        const ArcCurve circle(p.center, p.radius, p.normal, 0.0, 2.0 * kPi);
        const auto found =
            fem::geom::closestPoint(circle, at(-1.0, 2.0 * p.radius, 0.0), tolerance);
        CHECK(std::abs(found.t - (2.0 * kPi - 1.0)) <= 1e-12 + slack(p) / p.radius);
    }
}
