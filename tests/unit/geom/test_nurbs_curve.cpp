#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>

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

// Feature 016, T12 (design §4, §5.2; REQ-016-03, 05, NFR-016-03): the NURBS
// of the splines against the sum of the Cox-de Boor basis, its derivatives
// against finite differences, the rational circle against the circle and
// the closed periodic spline C2 at its seam; in the plane z = 0 and
// tilted, moved to 1e6 and scaled.

namespace {

using fem::geom::Box;
using fem::geom::Curve;
using fem::geom::CurveKind;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::NurbsCurve;
using fem::geom::planeFrame;
using fem::geom::PlaneFrame;
using fem::geom::SplineEntity;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;

// Where the tests are drawn: the plane of `normal` moved by `offset`, at
// `scale`.
struct Placement
{
    Vec3 offset = Vec3::Zero();
    double scale = 1.0;
    Vec3 normal = Vec3::UnitZ();

    [[nodiscard]] Vec3 map(const Vec3& local) const
    {
        const PlaneFrame f = planeFrame(normal);
        return offset + scale * (local.x() * f.x + local.y() * f.y + local.z() * f.z);
    }
    // The error of a point: 1e-12 of the size, and the rounding of the
    // coordinates far from the origin.
    [[nodiscard]] double slack() const { return 1e-12 * scale + 1e-15 * offset.norm(); }
};

std::vector<Placement> placements()
{
    const Vec3 far(1e6, -1e6, 1e6);
    const Vec3 tilted = Vec3(0.3, -0.5, 0.8).normalized();
    return {{},
            {.offset = far, .scale = 1.0, .normal = tilted},
            {.offset = far, .scale = 1e3},
            {.offset = far, .scale = 1e-3, .normal = tilted}};
}

// The reference: N_{i,p}(t) by the recursion of Cox and de Boor (0 / 0 =
// 0), on the half-open spans.
double basis(const std::vector<double>& u, std::size_t i, int p, double t)
{
    if (p == 0) {
        return u[i] <= t && t < u[i + 1] ? 1.0 : 0.0;
    }
    double value = 0.0;
    const double left = u[i + static_cast<std::size_t>(p)] - u[i];
    if (left > 0.0) {
        value += (t - u[i]) / left * basis(u, i, p - 1, t);
    }
    const double right = u[i + static_cast<std::size_t>(p) + 1] - u[i + 1];
    if (right > 0.0) {
        value += (u[i + static_cast<std::size_t>(p) + 1] - t) / right * basis(u, i + 1, p - 1, t);
    }
    return value;
}

// sum N_i w_i P_i / sum N_i w_i, relative to the first point.
Vec3 reference(int p, const std::vector<Vec3>& points, const std::vector<double>& knots,
               const std::vector<double>& weights, double t)
{
    Vec3 sum = Vec3::Zero();
    double w = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const double n = basis(knots, i, p, t) * weights[i];
        sum += n * (points[i] - points.front());
        w += n;
    }
    return points.front() + sum / w;
}

// A random clamped NURBS of degree p in the placement: some interior knots
// repeated.
struct Random
{
    int degree = 3;
    std::vector<Vec3> points;
    std::vector<double> knots;
    std::vector<double> weights;

    [[nodiscard]] NurbsCurve curve() const { return {degree, points, knots, weights, false}; }
};

Random randomNurbs(std::mt19937& random, const Placement& place, int degree)
{
    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    std::uniform_real_distribution<double> weight(0.5, 2.0);
    std::uniform_int_distribution<int> extra(0, 5);
    Random r;
    r.degree = degree;
    const std::size_t count = static_cast<std::size_t>(degree) + 1 + extra(random);
    for (std::size_t i = 0; i < count; ++i) {
        r.points.push_back(place.map(Vec3(unit(random), unit(random), 0.2 * unit(random))));
        r.weights.push_back(weight(random));
    }
    // Clamped: p + 1 zeros, the interior in order (one repeated, if any), p
    // + 1 ones.
    std::vector<double> interior;
    for (std::size_t i = 0; i + static_cast<std::size_t>(degree) + 1 < count; ++i) {
        interior.push_back(0.5 + 0.5 * unit(random));
    }
    if (interior.size() >= 2) {
        interior[1] = interior[0];
    }
    std::ranges::sort(interior);
    r.knots.assign(static_cast<std::size_t>(degree) + 1, 0.0);
    r.knots.insert(r.knots.end(), interior.begin(), interior.end());
    r.knots.insert(r.knots.end(), static_cast<std::size_t>(degree) + 1, 1.0);
    return r;
}

// The rational circle of radius r about c: degree 2, nine points on the
// square, the corners of weight sqrt(2) / 2.
NurbsCurve rationalCircle(const Placement& place)
{
    const double h = std::numbers::sqrt2 / 2.0;
    std::vector<Vec3> points;
    for (const auto& [x, y] : std::vector<std::pair<double, double>>{
             {1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}, {1, 0}}) {
        points.push_back(place.map(Vec3(x, y, 0)));
    }
    return {2,
            points,
            {0, 0, 0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1, 1, 1},
            {1, h, 1, h, 1, h, 1, h, 1},
            false};
}

} // namespace

TEST_CASE("a NURBS against the sum of the Cox-de Boor basis", "[geom][nurbs_curve]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    std::mt19937 random(2016);
    std::uniform_real_distribution<double> fraction(0.0, 1.0);
    for (int degree = 1; degree <= 5; ++degree) {
        for (int k = 0; k < 20; ++k) {
            const Random r = randomNurbs(random, place, degree);
            const NurbsCurve curve = r.curve();
            CHECK(curve.kind() == CurveKind::Spline);
            CHECK(curve.domain().t0 == 0.0);
            CHECK(curve.domain().t1 == 1.0);
            // The ends of a clamped curve are its first and last points.
            CHECK(curve.point(0.0) == r.points.front());
            CHECK((curve.point(1.0) - r.points.back()).norm() <= place.slack());
            std::vector<double> at{0.0};
            for (int s = 0; s < 30; ++s) {
                at.push_back(fraction(random));
            }
            at.insert(at.end(), r.knots.begin() + degree + 1, r.knots.end() - degree - 1);
            for (const double t : at) {
                INFO("degree " << degree << ", t " << t);
                const Vec3 expected = reference(degree, r.points, r.knots, r.weights, t);
                CHECK((curve.point(t) - expected).norm() <= 10.0 * place.slack());
            }
        }
    }
}

TEST_CASE("the derivatives of a NURBS against finite differences", "[geom][nurbs_curve]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    std::mt19937 random(7);
    for (int degree = 1; degree <= 5; ++degree) {
        for (int k = 0; k < 10; ++k) {
            const Random r = randomNurbs(random, place, degree);
            const NurbsCurve curve = r.curve();
            // Inside each span, away from the knots where they may jump.
            for (std::size_t i = 0; i + 1 < r.knots.size(); ++i) {
                const double lo = r.knots[i];
                const double hi = r.knots[i + 1];
                if (!(lo < hi)) {
                    continue;
                }
                const double h = 1e-4 * (hi - lo);
                for (const double f : {0.25, 0.6}) {
                    const double t = lo + f * (hi - lo);
                    INFO("degree " << degree << ", t " << t);
                    const auto d = curve.derivatives(t);
                    CHECK(d.point == curve.point(t));
                    const Vec3 first = (curve.point(t + h) - curve.point(t - h)) / (2.0 * h);
                    const Vec3 second =
                        (curve.point(t + h) - 2.0 * curve.point(t) + curve.point(t - h)) / (h * h);
                    // Relative to the size of the derivatives, plus the
                    // rounding of the points far from the origin.
                    const double size = d.first.norm() + d.second.norm() * (hi - lo);
                    CHECK((d.first - first).norm() <= 1e-6 * size + 2.0 * place.slack() / h);
                    // Not zero at degree 1 either: the weights bend the speed.
                    CHECK((d.second - second).norm() <=
                          1e-4 * (d.second.norm() + size) + 4.0 * place.slack() / (h * h));
                }
            }
        }
    }
}

TEST_CASE("the rational NURBS circle is a circle", "[geom][nurbs_curve]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const NurbsCurve circle = rationalCircle(place);
    const Vec3 center = place.map(Vec3::Zero());
    for (int k = 0; k <= 400; ++k) {
        const double t = k / 400.0;
        const auto d = circle.derivatives(t);
        INFO("t " << t);
        CHECK(std::abs((d.point - center).norm() - place.scale) <= 10.0 * place.slack());
        // The tangent across the radius.
        const Vec3 radial = (d.point - center).normalized();
        CHECK(std::abs(radial.dot(d.first.normalized())) <=
              1e-12 + 10.0 * place.slack() / place.scale);
    }
    // The quarter points.
    CHECK((circle.point(0.25) - place.map(Vec3(0, 1, 0))).norm() <= place.slack());
    CHECK((circle.point(0.5) - place.map(Vec3(-1, 0, 0))).norm() <= place.slack());
    // The knots of multiplicity 2 = p are breaks; the general length is 2 pi r.
    CHECK(circle.breaks() == std::vector<double>{0.0, 0.25, 0.5, 0.75, 1.0});
    CHECK(std::abs(fem::geom::length(circle) - 2.0 * kPi * place.scale) <=
          1e-10 * place.scale + 10.0 * place.slack());
    // The box: the control points, here the square around the circle.
    const Box box = circle.box();
    for (int k = 0; k <= 100; ++k) {
        const Vec3 p = circle.point(k / 100.0);
        CHECK(((box.min.array() - place.slack() <= p.array()).all() &&
               (p.array() <= box.max.array() + place.slack()).all()));
    }
}

TEST_CASE("a closed periodic NURBS is C2 at its seam", "[geom][nurbs_curve]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    // Six points, the first three repeated: uniform knots 0..12, the domain
    // [3, 9].
    std::vector<Vec3> points;
    for (int k = 0; k < 6; ++k) {
        const double a = 2.0 * kPi * k / 6.0;
        points.push_back(place.map(Vec3((1.0 + 0.3 * (k % 2)) * std::cos(a), std::sin(a), 0.0)));
    }
    points.push_back(points[0]);
    points.push_back(points[1]);
    points.push_back(points[2]);
    std::vector<double> knots;
    for (int k = 0; k <= 12; ++k) {
        knots.push_back(k);
    }
    const NurbsCurve closed(3, points, knots, {}, true);
    CHECK(closed.closed());
    CHECK(closed.domain().t0 == 3.0);
    CHECK(closed.domain().t1 == 9.0);
    CHECK(closed.point(9.0) == closed.point(3.0));
    // The uniform cubic has no breaks inside.
    CHECK(closed.breaks() == std::vector<double>{3.0, 9.0});
    // The end of the open piece, not folded back to the start, against the
    // start: the point, the tangent and the curvature.
    const std::unique_ptr<Curve> open = closed.piece(3.0, 9.0);
    CHECK_FALSE(open->closed());
    const auto start = closed.derivatives(3.0);
    const auto end = open->derivatives(9.0);
    CHECK((end.point - start.point).norm() <= 10.0 * place.slack());
    CHECK((end.first - start.first).norm() <= 1e-12 * place.scale);
    CHECK((end.second - start.second).norm() <= 1e-12 * place.scale);
    // A piece keeps the parameters.
    const std::unique_ptr<Curve> part = closed.piece(4.0, 7.5);
    CHECK(part->domain().t0 == 4.0);
    CHECK(part->domain().t1 == 7.5);
    CHECK(part->point(5.3) == closed.point(5.3));
}

TEST_CASE("the breaks of a NURBS are its knots of multiplicity >= degree", "[geom][nurbs_curve]")
{
    std::vector<Vec3> points;
    points.reserve(10);
    for (int k = 0; k < 10; ++k) {
        points.emplace_back(k, k % 2, 0.0);
    }
    // Degree 3: 2 a double knot, 3 a triple one.
    const NurbsCurve curve(3, points, {0, 0, 0, 0, 1, 2, 2, 3, 3, 3, 4, 4, 4, 4}, {}, false);
    CHECK(curve.breaks() == std::vector<double>{0.0, 3.0, 4.0});
    // The curve passes through a control point at the triple knot.
    CHECK((curve.point(3.0) - points[6]).norm() <= 1e-15);
    // Degree 1: every knot inside.
    const NurbsCurve polygon(1, {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0)}, {0, 0, 1, 2, 2}, {},
                             false);
    CHECK(polygon.breaks() == std::vector<double>{0.0, 1.0, 2.0});
    CHECK((polygon.point(1.5) - Vec3(1, 0.5, 0)).norm() <= 1e-15);
}

TEST_CASE("the NURBS that cannot be made", "[geom][nurbs_curve]")
{
    const std::vector<Vec3> four{Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0)};
    const std::vector<double> knots{0, 0, 0, 0, 1, 1, 1, 1};
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK_NOTHROW(NurbsCurve(3, four, knots, {}, false));
    CHECK_THROWS_AS(NurbsCurve(0, four, {0, 0, 1, 1}, {}, false), std::invalid_argument);
    CHECK_THROWS_AS(NurbsCurve(6, four, knots, {}, false), std::invalid_argument);
    CHECK_THROWS_AS(NurbsCurve(4, four, {0, 0, 0, 0, 0, 1, 1, 1, 1}, {}, false),
                    std::invalid_argument);
    CHECK_THROWS_AS(NurbsCurve(3, four, {0, 0, 0, 1, 1, 1, 1}, {}, false), std::invalid_argument);
    CHECK_THROWS_AS(NurbsCurve(3, four, {0, 0, 0, 1, 0, 1, 1, 1}, {}, false),
                    std::invalid_argument);
    CHECK_THROWS_AS(NurbsCurve(3, four, {0, 0, 0, 0, nan, 1, 1, 1}, {}, false),
                    std::invalid_argument);
    CHECK_THROWS_AS(NurbsCurve(3, four, {1, 1, 1, 1, 1, 1, 1, 1}, {}, false),
                    std::invalid_argument);
    CHECK_THROWS_AS(NurbsCurve(3, four, knots, {1, 1, 1}, false), std::invalid_argument);
    CHECK_THROWS_AS(NurbsCurve(3, four, knots, {1, 0, 1, 1}, false), std::invalid_argument);
    CHECK_THROWS_AS(NurbsCurve(3, four, knots, {1, -1, 1, 1}, false), std::invalid_argument);
    CHECK_THROWS_AS(NurbsCurve(3, {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(nan, 1, 0), Vec3(0, 1, 0)},
                               knots, {}, false),
                    std::invalid_argument);
}

TEST_CASE("the curve of a spline entity", "[geom][nurbs_curve]")
{
    const NurbsCurve circle = rationalCircle({});
    SplineEntity spline{.degree = 2,
                        .knots = {0, 0, 0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1, 1, 1},
                        .weights = {1, std::numbers::sqrt2 / 2.0, 1, std::numbers::sqrt2 / 2.0, 1,
                                    std::numbers::sqrt2 / 2.0, 1, std::numbers::sqrt2 / 2.0, 1}};
    const std::vector<Vec3> square{Vec3(1, 0, 0),  Vec3(1, 1, 0),  Vec3(0, 1, 0),
                                   Vec3(-1, 1, 0), Vec3(-1, 0, 0), Vec3(-1, -1, 0),
                                   Vec3(0, -1, 0), Vec3(1, -1, 0), Vec3(1, 0, 0)};
    spline.controlPoints = square;
    const Entity entity{.id = EntityId{3}, .shape = spline};
    const std::unique_ptr<Curve> curve = fem::geom::curveOf(entity);
    REQUIRE(curve != nullptr);
    CHECK(curve->kind() == CurveKind::Spline);
    CHECK((curve->point(0.3) - circle.point(0.3)).norm() <= 1e-15);
    // Its segments, its ends and an intersection, by the general paths.
    CHECK(fem::geom::segmentsOf(entity).size() > 8);
    // Open (its ends meet, but it is not periodic): its two ends (T13).
    CHECK(fem::geom::verticesOf(entity).size() == 2);
    const fem::geom::LineCurve line(Vec3(-2, 0, 0), Vec3(2, 0, 0));
    const auto found = fem::geom::intersect(*curve, line, 1e-9);
    REQUIRE(found.crossings.size() == 2);
    CHECK((found.crossings[0].point - Vec3(1, 0, 0)).norm() <= 1e-9);
    CHECK((found.crossings[1].point - Vec3(-1, 0, 0)).norm() <= 1e-9);
}

// Feature 017, T04 (design §5.2; REQ-017-17): knot insertion keeps the
// curve, point for point, and so does the clamped part of a spline.
namespace {

constexpr int kSamples = 200;

std::unique_ptr<Curve> curveOfSpline(const SplineEntity& spline)
{
    return fem::geom::curveOf(Entity{.id = EntityId{1}, .shape = spline});
}

// The largest distance between the two splines at kSamples + 1 parameters
// of [a, b], relative to the size of the control points.
double gap(const SplineEntity& one, const SplineEntity& other, double a, double b)
{
    const auto c1 = curveOfSpline(one);
    const auto c2 = curveOfSpline(other);
    double worst = 0.0;
    for (int k = 0; k <= kSamples; ++k) {
        const double t = a + (b - a) * k / kSamples;
        worst = std::max(worst, (c1->point(t) - c2->point(t)).norm());
    }
    double size = 1.0;
    for (const Vec3& p : one.controlPoints) {
        size = std::max(size, p.norm());
    }
    return worst / size;
}

SplineEntity rationalCircle()
{
    const double w = std::sqrt(0.5);
    return SplineEntity{.degree = 2,
                        .controlPoints = {Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0),
                                          Vec3(-1, 1, 0), Vec3(-1, 0, 0), Vec3(-1, -1, 0),
                                          Vec3(0, -1, 0), Vec3(1, -1, 0), Vec3(1, 0, 0)},
                        .knots = {0, 0, 0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1, 1, 1},
                        .weights = {1, w, 1, w, 1, w, 1, w, 1}};
}

SplineEntity weightedCubic(const Vec3& at)
{
    return SplineEntity{.degree = 3,
                        .controlPoints = {at, at + Vec3(1, 2, 0), at + Vec3(3, 3, 1),
                                          at + Vec3(4, 0, 2), at + Vec3(6, -1, 0),
                                          at + Vec3(7, 1, 1)},
                        .knots = {0, 0, 0, 0, 0.3, 0.7, 1, 1, 1, 1},
                        .weights = {1.0, 0.5, 2.0, 1.5, 0.8, 1.0}};
}

SplineEntity periodicCubic()
{
    const std::vector<Vec3> cv = {Vec3(0, 0, 0), Vec3(3, 0, 1), Vec3(4, 2, 0), Vec3(2, 4, 1),
                                  Vec3(-1, 3, 0)};
    const auto spline = fem::geom::splineControlPoints(cv, 3, true, 1e-9);
    REQUIRE(spline.has_value());
    return spline.value_or(SplineEntity{});
}

} // namespace

TEST_CASE("knot insertion keeps the curve", "[geom][nurbs_curve]")
{
    const double far = GENERATE(0.0, 1e6);
    const SplineEntity cubic = weightedCubic(Vec3(far, -far, 0));

    SECTION("a new knot, once and up to p")
    {
        for (const int times : {1, 2, 3, 7}) {
            const SplineEntity more = fem::geom::insertKnot(cubic, 0.45, times);
            const auto added = static_cast<std::size_t>(std::min(times, 3));
            CHECK(more.knots.size() == cubic.knots.size() + added);
            CHECK(more.controlPoints.size() == cubic.controlPoints.size() + added);
            CHECK(more.weights.size() == more.controlPoints.size());
            CHECK(gap(cubic, more, 0.0, 1.0) <= 1e-13);
        }
    }
    SECTION("a knot already there, up to p")
    {
        const SplineEntity more = fem::geom::insertKnot(cubic, 0.3, 5);
        CHECK(std::ranges::count(more.knots, 0.3) == 3);
        CHECK(gap(cubic, more, 0.0, 1.0) <= 1e-13);
        // At multiplicity p the curve passes through a control point.
        const auto curve = curveOfSpline(more);
        CHECK(std::ranges::any_of(more.controlPoints, [&](const Vec3& p) {
            return (p - curve->point(0.3)).norm() <= 1e-12 * (1.0 + far);
        }));
    }
    SECTION("at the clamped ends nothing changes")
    {
        CHECK(fem::geom::insertKnot(cubic, 0.0, 2).knots == cubic.knots);
        CHECK(fem::geom::insertKnot(cubic, 1.0, 2).knots == cubic.knots);
    }
    SECTION("outside the domain it throws")
    {
        CHECK_THROWS_AS(fem::geom::insertKnot(cubic, 1.5, 1), std::invalid_argument);
    }
}

TEST_CASE("knot insertion in the rational circle", "[geom][nurbs_curve]")
{
    const SplineEntity circle = rationalCircle();
    const SplineEntity more = fem::geom::insertKnot(fem::geom::insertKnot(circle, 0.1, 1), 0.6, 2);
    CHECK(gap(circle, more, 0.0, 1.0) <= 1e-14);
    const auto curve = curveOfSpline(more);
    for (int k = 0; k <= kSamples; ++k) {
        CHECK(std::abs(curve->point(static_cast<double>(k) / kSamples).norm() - 1.0) <= 1e-14);
    }
    CHECK(fem::geom::insertKnot(circle, 0.1, 1).fitPoints.empty());
    // Without weights, there are still none.
    SplineEntity plain = weightedCubic(Vec3::Zero());
    plain.weights.clear();
    CHECK(fem::geom::insertKnot(plain, 0.5, 2).weights.empty());
}

TEST_CASE("the clamped part of a spline", "[geom][nurbs_curve]")
{
    SECTION("a periodic spline opened over its domain")
    {
        const SplineEntity closed = periodicCubic();
        const auto domain = curveOfSpline(closed)->domain();
        const SplineEntity open = fem::geom::clampedPart(closed, domain.t0, domain.t1);
        CHECK_FALSE(open.closed);
        CHECK(std::ranges::count(open.knots, domain.t0) == 4);
        CHECK(std::ranges::count(open.knots, domain.t1) == 4);
        CHECK(open.knots.size() == open.controlPoints.size() + 4);
        CHECK(gap(closed, open, domain.t0, domain.t1) <= 1e-13);
        // It starts and ends at the seam point, now a control point.
        const auto curve = curveOfSpline(closed);
        CHECK((open.controlPoints.front() - curve->point(domain.t0)).norm() <= 1e-13);
        CHECK((open.controlPoints.back() - curve->point(domain.t0)).norm() <= 1e-13);
    }
    SECTION("a part inside, of a periodic and of an open spline")
    {
        const SplineEntity closed = periodicCubic();
        const auto domain = curveOfSpline(closed)->domain();
        const double a = domain.t0 + 0.3 * (domain.t1 - domain.t0);
        const double b = domain.t0 + 0.85 * (domain.t1 - domain.t0);
        const SplineEntity part = fem::geom::clampedPart(closed, a, b);
        const auto partCurve = curveOfSpline(part);
        CHECK(partCurve->domain().t0 == a);
        CHECK(partCurve->domain().t1 == b);
        CHECK(gap(closed, part, a, b) <= 1e-13);

        const SplineEntity cubic = weightedCubic(Vec3(1e6, 0, 0));
        for (const auto& [from, to] : {std::pair(0.0, 1.0), std::pair(0.0, 0.3),
                                       std::pair(0.3, 0.7), std::pair(0.12, 0.95)}) {
            const SplineEntity piece = fem::geom::clampedPart(cubic, from, to);
            CHECK(piece.weights.size() == piece.controlPoints.size());
            CHECK(gap(cubic, piece, from, to) <= 1e-13);
        }
        CHECK(fem::geom::clampedPart(cubic, 0.0, 1.0).controlPoints == cubic.controlPoints);
    }
    SECTION("an empty part or one outside throws")
    {
        const SplineEntity cubic = weightedCubic(Vec3::Zero());
        CHECK_THROWS_AS(fem::geom::clampedPart(cubic, 0.5, 0.5), std::invalid_argument);
        CHECK_THROWS_AS(fem::geom::clampedPart(cubic, -0.1, 0.5), std::invalid_argument);
    }
}
