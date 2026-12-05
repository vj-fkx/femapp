#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <stdexcept>
#include <vector>

// Feature 016, T11 (design §4, §5.2; REQ-016-02, 05, NFR-016-03): the
// ellipse and the elliptical arc as a curve, against their formulas, with
// normals +Z and tilted, moved to 1e6 and scaled; the length against the
// Gauss-Kummer series, the closest point against a dense search, the box
// against the points, and the angles of the command as eccentric anomalies.

namespace {

using fem::geom::Box;
using fem::geom::Curve;
using fem::geom::CurveKind;
using fem::geom::EllipseCurve;
using fem::geom::EllipseEntity;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;

// Where the tests are drawn: the ellipse of semi-axes `major` and `ratio`
// times it, about `center`, its major axis along `axis` (across `normal`).
struct Placement
{
    Vec3 center = Vec3::Zero();
    double major = 1.0;
    Vec3 normal = Vec3::UnitZ();
    Vec3 axis = Vec3::UnitX();

    [[nodiscard]] EllipseCurve ellipse(double ratio, double start = 0.0,
                                       double sweep = 2.0 * kPi) const
    {
        return {center, major * axis, ratio, normal, start, sweep};
    }
    // The error of a point: 1e-12 of the size, plus the rounding of its
    // coordinates far from the origin.
    [[nodiscard]] double slack() const { return 1e-12 * major + 1e-15 * center.norm(); }
};

std::vector<Placement> placements()
{
    const Vec3 tilted = Vec3(0.3, -0.5, 0.8).normalized();
    // An axis across the tilted normal.
    const Vec3 across = tilted.cross(Vec3(1.0, 2.0, -0.5)).normalized();
    const Vec3 far(1e6, -1e6, 1e6);
    return {{},
            {.center = far, .major = 1.0, .normal = tilted, .axis = across},
            {.center = far, .major = 1e3, .normal = Vec3::UnitZ(), .axis = Vec3(0.6, 0.8, 0.0)},
            {.center = far, .major = 1e-3, .normal = tilted, .axis = across}};
}

// The perimeter of the whole ellipse by the Gauss-Kummer series:
// pi (a + b) sum over n of binomial(1/2, n)^2 h^n, h = ((a - b) / (a + b))^2.
double gaussKummer(double a, double b)
{
    const double h = std::pow((a - b) / (a + b), 2.0);
    double sum = 1.0;
    double coefficient = 1.0; // binomial(1/2, n)
    double power = 1.0;
    for (int n = 1; n < 100000; ++n) {
        coefficient *= (0.5 - (n - 1)) / n;
        power *= h;
        const double term = coefficient * coefficient * power;
        sum += term;
        if (term < 1e-18 * sum) {
            break;
        }
    }
    return kPi * (a + b) * sum;
}

bool inside(const Box& box, const Vec3& p, double slack)
{
    return (box.min.array() - slack <= p.array()).all() &&
           (p.array() <= box.max.array() + slack).all();
}

} // namespace

TEST_CASE("an ellipse is its formula", "[geom][ellipse_curve]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("center " << place.center.transpose() << ", major " << place.major);
    const EllipseCurve ellipse = place.ellipse(0.4);
    const auto& f = ellipse.frame();
    const double slack = place.slack();

    CHECK(ellipse.kind() == CurveKind::Ellipse);
    CHECK(ellipse.closed());
    CHECK((f.x - place.axis).norm() <= 1e-15);
    CHECK((f.y - place.normal.cross(place.axis)).norm() <= 1e-15);
    CHECK((ellipse.majorAxis() - place.major * place.axis).norm() <= 1e-15 * place.major);
    CHECK((ellipse.minorAxis() - 0.4 * place.major * f.y).norm() <= 1e-15 * place.major);
    CHECK(std::abs(ellipse.ratio() - 0.4) <= 1e-15);

    for (const double t : {0.0, 0.3, kPi / 2.0, 2.0, kPi, 4.5, 2.0 * kPi}) {
        INFO("t = " << t);
        const Vec3 expected =
            place.center + place.major * std::cos(t) * f.x + 0.4 * place.major * std::sin(t) * f.y;
        CHECK((ellipse.point(t) - expected).norm() <= slack);
    }
    // The end of the whole ellipse is exactly its start.
    CHECK(ellipse.point(2.0 * kPi) == ellipse.point(0.0));

    // The derivatives against the finite differences.
    const double h = 1e-4;
    for (const double t : {0.4, 2.2, 5.0}) {
        const auto d = ellipse.derivatives(t);
        const Vec3 first = (ellipse.point(t + h) - ellipse.point(t - h)) / (2.0 * h);
        const Vec3 second =
            (ellipse.point(t + h) - 2.0 * ellipse.point(t) + ellipse.point(t - h)) / (h * h);
        CHECK((d.first - first).norm() <= 1e-8 * place.major + slack / h);
        CHECK((d.second - second).norm() <= 1e-6 * place.major + 4.0 * slack / (h * h));
        CHECK(d.point == ellipse.point(t));
    }

    // A piece keeps the parameters.
    const std::unique_ptr<Curve> piece = ellipse.piece(1.0, 2.5);
    CHECK(piece->domain().t0 == 1.0);
    CHECK(piece->domain().t1 == 2.5);
    CHECK_FALSE(piece->closed());
    CHECK((piece->point(1.7) - ellipse.point(1.7)).norm() <= 2.0 * slack);
}

TEST_CASE("an ellipse with an axis not across its normal", "[geom][ellipse_curve]")
{
    // The part across the normal is the axis.
    const EllipseCurve ellipse(Vec3::Zero(), Vec3(2.0, 0.0, 1.0), 0.5, Vec3::UnitZ(), 0.0,
                               2.0 * kPi);
    CHECK((ellipse.majorAxis() - Vec3(2.0, 0.0, 0.0)).norm() <= 1e-15);
    CHECK((ellipse.point(kPi / 2.0) - Vec3(0.0, 1.0, 0.0)).norm() <= 1e-15);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const Vec3 x = Vec3::UnitX();
    const Vec3 z = Vec3::UnitZ();
    CHECK_THROWS_AS(EllipseCurve(Vec3::Zero(), z, 0.5, z, 0.0, 1.0), std::invalid_argument);
    CHECK_THROWS_AS(EllipseCurve(Vec3::Zero(), Vec3::Zero(), 0.5, z, 0.0, 1.0),
                    std::invalid_argument);
    CHECK_THROWS_AS(EllipseCurve(Vec3::Zero(), x, 0.0, z, 0.0, 1.0), std::invalid_argument);
    CHECK_THROWS_AS(EllipseCurve(Vec3::Zero(), x, 1.5, z, 0.0, 1.0), std::invalid_argument);
    CHECK_THROWS_AS(EllipseCurve(Vec3::Zero(), x, nan, z, 0.0, 1.0), std::invalid_argument);
    CHECK_THROWS_AS(EllipseCurve(Vec3::Zero(), x, 0.5, Vec3::Zero(), 0.0, 1.0),
                    std::invalid_argument);
    CHECK_THROWS_AS(EllipseCurve(Vec3::Zero(), x, 0.5, z, 0.0, 0.0), std::invalid_argument);
    CHECK_THROWS_AS(EllipseCurve(Vec3::Zero(), x, 0.5, z, 0.0, 7.0), std::invalid_argument);
    CHECK_THROWS_AS(EllipseCurve(Vec3::Zero(), x, 0.5, z, nan, 1.0), std::invalid_argument);
}

TEST_CASE("the length of an ellipse against the Gauss-Kummer series", "[geom][ellipse_curve]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("center " << place.center.transpose() << ", major " << place.major);
    for (const double ratio : {1.0, 0.8, 0.5, 0.2, 0.05}) {
        INFO("ratio " << ratio);
        const EllipseCurve ellipse = place.ellipse(ratio);
        const double expected = gaussKummer(place.major, ratio * place.major);
        const double total = fem::geom::length(ellipse);
        // REQ-015-02: 1e-10 relative.
        CHECK(std::abs(total - expected) <= 1e-10 * expected);
        // A quarter, by the symmetry; and an arc across the seam.
        CHECK(std::abs(fem::geom::length(ellipse, 0.0, kPi / 2.0) - expected / 4.0) <=
              1e-10 * expected);
        const EllipseCurve arc = place.ellipse(ratio, -kPi / 2.0, kPi);
        CHECK(std::abs(fem::geom::length(arc) - expected / 2.0) <= 1e-10 * expected);
    }
    // The circle of ratio 1: 2 pi a.
    CHECK(std::abs(fem::geom::length(place.ellipse(1.0)) - 2.0 * kPi * place.major) <=
          1e-10 * place.major);
}

TEST_CASE("the closest point of an ellipse against a dense search", "[geom][ellipse_curve]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("center " << place.center.transpose() << ", major " << place.major);
    const double tolerance = 1e-9 * std::max(1.0, 10.0 * place.major);
    std::mt19937 random(2016);
    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    for (const double ratio : {0.9, 0.3}) {
        const EllipseCurve whole = place.ellipse(ratio);
        const EllipseCurve arc = place.ellipse(ratio, 2.5, 4.0);
        for (const EllipseCurve* curve : {&whole, &arc}) {
            const auto d = curve->domain();
            // The dense search, refined by golden sections around its best.
            const auto dense = [&](const Vec3& p) {
                constexpr int kSamples = 20000;
                double best = std::numeric_limits<double>::infinity();
                int at = 0;
                for (int k = 0; k <= kSamples; ++k) {
                    const double t = d.t0 + (d.t1 - d.t0) * k / kSamples;
                    const double distance = (curve->point(t) - p).norm();
                    if (distance < best) {
                        best = distance;
                        at = k;
                    }
                }
                const double step = (d.t1 - d.t0) / kSamples;
                double lo = std::max(d.t0, d.t0 + (at - 1) * step);
                double hi = std::min(d.t1, d.t0 + (at + 1) * step);
                for (int k = 0; k < 100; ++k) {
                    const double m1 = lo + 0.382 * (hi - lo);
                    const double m2 = lo + 0.618 * (hi - lo);
                    if ((curve->point(m1) - p).norm() < (curve->point(m2) - p).norm()) {
                        hi = m2;
                    } else {
                        lo = m1;
                    }
                }
                return std::min(best, (curve->point(0.5 * (lo + hi)) - p).norm());
            };
            for (int k = 0; k < 60; ++k) {
                const Vec3 offset =
                    1.6 * place.major * Vec3(unit(random), unit(random), 0.3 * unit(random));
                const Vec3 p = place.center + offset;
                const auto found = fem::geom::closestPoint(*curve, p, tolerance);
                INFO("ratio " << ratio << ", p " << offset.transpose());
                CHECK(std::abs(found.distance - dense(p)) <= tolerance);
                CHECK((curve->point(found.t) - found.point).norm() <= 2.0 * place.slack());
                CHECK(d.t0 <= found.t);
                CHECK(found.t <= d.t1);
            }
        }
    }
}

TEST_CASE("the box of an ellipse is the tightest", "[geom][ellipse_curve]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("center " << place.center.transpose() << ", major " << place.major);
    const double slack = place.slack();
    for (const auto& [start, sweep] : {std::pair{0.0, 2.0 * kPi}, std::pair{0.3, 1.0},
                                       std::pair{-2.0, 3.5}, std::pair{4.0, 5.9}}) {
        INFO("start " << start << ", sweep " << sweep);
        const EllipseCurve ellipse = place.ellipse(0.35, start, sweep);
        const Box box = ellipse.box();
        Vec3 low = Vec3::Constant(std::numeric_limits<double>::infinity());
        Vec3 high = -low;
        constexpr int kSamples = 100000;
        int outside = 0;
        for (int k = 0; k <= kSamples; ++k) {
            const Vec3 p = ellipse.point(start + sweep * k / kSamples);
            outside += inside(box, p, slack) ? 0 : 1;
            low = low.cwiseMin(p);
            high = high.cwiseMax(p);
        }
        CHECK(outside == 0);
        // The samples come within (2 pi / kSamples)^2 a / 2 of each face.
        const double gap = 2.5e-9 * place.major + slack;
        CHECK(((box.min - low).cwiseAbs().array() <= gap).all());
        CHECK(((box.max - high).cwiseAbs().array() <= gap).all());
    }
}

TEST_CASE("the angles of the command as eccentric anomalies", "[geom][ellipse_curve]")
{
    const Placement place = GENERATE(from_range(placements()));
    for (const double ratio : {1.0, 0.6, 0.1}) {
        const EllipseCurve ellipse = place.ellipse(ratio);
        const auto& f = ellipse.frame();
        for (const double angle :
             {0.0, 0.5, kPi / 2.0, 2.0, kPi, 4.0, 3.0 * kPi / 2.0, 6.0, -1.0, 8.0}) {
            INFO("ratio " << ratio << ", angle " << angle);
            const double t = fem::geom::eccentricAnomaly(angle, ratio);
            // The same turn as the angle.
            CHECK(std::abs(t - angle) <= kPi);
            // The point at t is in the direction of the angle from the center
            // (relative to it, without the rounding far from the origin).
            const Vec3 v = std::cos(t) * ellipse.majorAxis() + std::sin(t) * ellipse.minorAxis();
            const double seen = std::atan2(v.dot(f.y), v.dot(f.x));
            CHECK(std::abs(std::remainder(seen - angle, 2.0 * kPi)) <= 1e-9);
        }
        CHECK(fem::geom::eccentricAnomaly(0.0, ratio) == 0.0);
        CHECK(std::abs(fem::geom::eccentricAnomaly(kPi / 2.0, ratio) - kPi / 2.0) <= 1e-15);
    }
    // A circle: the angle itself.
    CHECK(std::abs(fem::geom::eccentricAnomaly(1.234, 1.0) - 1.234) <= 1e-15);
}

TEST_CASE("the curve of an ellipse entity", "[geom][ellipse_curve]")
{
    const EllipseEntity whole{.center = Vec3(1, 2, 3), .majorAxis = Vec3(0, 2, 0), .ratio = 0.5};
    const std::unique_ptr<Curve> curve =
        fem::geom::curveOf(Entity{.id = EntityId{1}, .shape = whole});
    REQUIRE(curve != nullptr);
    REQUIRE(curve->kind() == CurveKind::Ellipse);
    CHECK(curve->closed());
    CHECK((curve->point(0.0) - Vec3(1, 4, 3)).norm() <= 1e-15);
    // y = normal x x = Z x Y = -X.
    CHECK((curve->point(kPi / 2.0) - Vec3(0, 2, 3)).norm() <= 1e-15);

    // An arc from 1 to 0.5: across the seam, as the DXF.
    EllipseEntity arc = whole;
    arc.startParameter = 1.0;
    arc.endParameter = 0.5;
    const std::unique_ptr<Curve> part = fem::geom::curveOf(Entity{.id = EntityId{2}, .shape = arc});
    CHECK(part->domain().t0 == 1.0);
    CHECK(std::abs(part->domain().t1 - (0.5 + 2.0 * kPi)) <= 1e-15);
    CHECK_FALSE(part->closed());
    // Its ends, its segments and its intersections, by the general paths.
    CHECK(fem::geom::verticesOf(Entity{.id = EntityId{2}, .shape = arc}).size() == 2);
    CHECK(fem::geom::segmentsOf(Entity{.id = EntityId{1}, .shape = whole}).size() > 8);
    const fem::geom::LineCurve line(Vec3(1, -1, 3), Vec3(1, 5, 3));
    const auto found = fem::geom::intersect(*curve, line, 1e-9);
    REQUIRE(found.crossings.size() == 2);
    CHECK((found.crossings[0].point - Vec3(1, 4, 3)).norm() <= 1e-9);
    CHECK((found.crossings[1].point - Vec3(1, 0, 3)).norm() <= 1e-9);
}
