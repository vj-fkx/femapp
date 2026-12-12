#include "test_curves.hpp"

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

// Feature 016, T10 (design §5.1, §5.2; REQ-016-04, 05): the polyline with
// arc pieces, against the formulas and the general paths of the 015, in the
// plane z = 0 and tilted, moved to 1e6 and scaled; without bulges, the
// polyline of the 015 bit for bit.

namespace {

using fem::geom::ArcCurve;
using fem::geom::Box;
using fem::geom::Curve;
using fem::geom::CurveIntersection;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LineCurve;
using fem::geom::planeFrame;
using fem::geom::PlaneFrame;
using fem::geom::PolylineCurve;
using fem::geom::PolylineEntity;
using fem::geom::Vec3;
using fem::geom::test::Moved;

constexpr double kPi = std::numbers::pi;

// Where the tests are drawn: the plane of `normal` moved by `offset`, at
// `scale`. The polylines are given in the axes of the plane.
struct Placement
{
    Vec3 offset = Vec3::Zero();
    double scale = 1.0;
    Vec3 normal = Vec3::UnitZ();

    [[nodiscard]] Vec3 map(double x, double y) const
    {
        const PlaneFrame f = planeFrame(normal);
        return offset + scale * (x * f.x + y * f.y);
    }
    [[nodiscard]] std::vector<Vec3> map(const std::vector<std::pair<double, double>>& xy) const
    {
        std::vector<Vec3> out;
        out.reserve(xy.size());
        for (const auto& [x, y] : xy) {
            out.push_back(map(x, y));
        }
        return out;
    }
    // The error of a point: 1e-12 of the size, and the rounding of the
    // coordinates far from the origin.
    [[nodiscard]] double slack() const { return 1e-12 * scale + 1e-15 * offset.norm(); }
    // The tolerance of a drawing of this size (Drawing::tolerance).
    [[nodiscard]] double tolerance() const { return 1e-9 * std::max(1.0, 10.0 * scale); }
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

// Below (bulge 1) the chord from (0, 0) to (2, 0): the half circle about
// (1, 0) through (1, -1); then straight up to (2, 3); then the quarter
// circle (bulge tan(pi / 8)) to (0, 3), about (1, 2), through its top.
PolylineCurve sample(const Placement& place)
{
    return {place.map({{0, 0}, {2, 0}, {2, 3}, {0, 3}}), false,
            std::vector<double>{1.0, 0.0, std::tan(kPi / 8.0)}, place.normal};
}

// The same curve through the general paths of the 015 (CurveKind::Other).
Moved general(const Curve& curve)
{
    return {std::shared_ptr<const Curve>(curve.piece(curve.domain().t0, curve.domain().t1)),
            Vec3::Zero(), 1.0};
}

bool near(const Vec3& a, const Vec3& b, double tolerance)
{
    return (a - b).norm() <= tolerance;
}

} // namespace

TEST_CASE("the arc pieces of a polyline", "[geom][polyline_bulge]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const PolylineCurve curve = sample(place);
    const double slack = place.slack();

    CHECK(curve.hasArcs());
    CHECK_FALSE(curve.straight(0));
    CHECK(curve.straight(1));
    CHECK_FALSE(curve.straight(2));
    CHECK_THROWS_AS(curve.arcAt(1), std::invalid_argument);

    SECTION("the arc of each piece")
    {
        const ArcCurve& half = curve.arcAt(0);
        CHECK(near(half.center(), place.map(1, 0), slack));
        CHECK(std::abs(half.radius() - place.scale) <= slack);
        CHECK(std::abs(half.sweep() - kPi) <= 1e-15);
        const ArcCurve& quarter = curve.arcAt(2);
        CHECK(near(quarter.center(), place.map(1, 2), slack));
        CHECK(std::abs(quarter.radius() - std::numbers::sqrt2 * place.scale) <= slack);
        CHECK(std::abs(quarter.sweep() - kPi / 2.0) <= 1e-15);
    }
    SECTION("the points: the vertices exactly, the arcs linear in the angle")
    {
        const std::vector<Vec3> v = place.map({{0, 0}, {2, 0}, {2, 3}, {0, 3}});
        for (std::size_t k = 0; k < v.size(); ++k) {
            CHECK(curve.point(static_cast<double>(k)) == v[k]);
        }
        CHECK(near(curve.point(0.5), place.map(1, -1), slack));
        CHECK(near(curve.point(0.25), place.map(1 - std::sqrt(0.5), -std::sqrt(0.5)), slack));
        CHECK(near(curve.point(1.5), place.map(2, 1.5), slack));
        CHECK(near(curve.point(2.5), place.map(1, 2 + std::numbers::sqrt2), slack));
    }
    SECTION("the derivatives: the arc's, times the angle per unit of t")
    {
        // At the bottom of the half circle, moving along +x at r pi.
        const auto d = curve.derivatives(0.5);
        CHECK(near(d.first, place.map(kPi, 0) - place.map(0, 0), 1e3 * slack));
        CHECK(near(d.second, place.map(0, kPi * kPi) - place.map(0, 0), 1e3 * slack));
        // Against the finite difference.
        const double h = 1e-3;
        const Vec3 difference = (curve.point(2.3 + h) - curve.point(2.3 - h)) / (2.0 * h);
        CHECK(near(curve.derivatives(2.3).first, difference, 1e-5 * place.scale + slack / h));
    }
    SECTION("the box: the vertices and the extremes of the arcs")
    {
        const Box box = curve.box();
        for (const double t : fem::geom::tessellate(curve, 1e-4 * place.scale)) {
            const Vec3 p = curve.point(t);
            CHECK(((box.min.array() - slack <= p.array()).all() &&
                   (p.array() <= box.max.array() + slack).all()));
        }
        // The bottom of the half circle and the top of the quarter one are in it.
        if (place.normal == Vec3::UnitZ()) {
            CHECK(std::abs(box.min.y() - place.map(1, -1).y()) <= slack);
            CHECK(std::abs(box.max.y() - place.map(1, 2 + std::numbers::sqrt2).y()) <= slack);
        }
    }
}

TEST_CASE("the length and the division of a polyline with arcs", "[geom][polyline_bulge]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const PolylineCurve curve = sample(place);
    const double s = place.scale;
    const double half = kPi * s;
    const double quarter = std::numbers::sqrt2 * kPi / 2.0 * s;
    const double total = half + 3.0 * s + quarter;
    // The vertices far from the origin are rounded: the curve is exact for
    // them, not for the ideal shape.
    const double lengthSlack = 1e-12 * total + 10.0 * place.slack();
    const double parameterSlack = 1e-12 + 10.0 * place.slack() / s;

    CHECK(std::abs(fem::geom::length(curve) - total) <= lengthSlack);
    CHECK(std::abs(fem::geom::length(curve, 0.0, 0.5) - half / 2.0) <= lengthSlack);
    CHECK(std::abs(fem::geom::length(curve, 0.5, 2.5) - (half / 2.0 + 3.0 * s + quarter / 2.0)) <=
          lengthSlack);
    // The general path agrees within its 1e-10.
    CHECK(std::abs(fem::geom::length(general(curve)) - total) <= 1e-9 * total + lengthSlack);

    // The parameter at a length: linear in the length on each piece.
    CHECK(std::abs(fem::geom::parameterAtLength(curve, 0.0, half / 4.0) - 0.25) <= parameterSlack);
    CHECK(std::abs(fem::geom::parameterAtLength(curve, 0.0, half + 1.5 * s) - 1.5) <=
          parameterSlack);
    CHECK(std::abs(fem::geom::parameterAtLength(curve, 1.0, 3.0 * s + quarter / 2.0) - 2.5) <=
          parameterSlack);

    // Equal parts of the length.
    const std::vector<double> fractions{0.0, 0.2, 0.4, 0.6, 0.8, 1.0};
    const std::vector<double> t = fem::geom::divide(curve, 0.0, 3.0, fractions);
    REQUIRE(t.size() == fractions.size());
    for (std::size_t k = 0; k < t.size(); ++k) {
        CHECK(std::abs(fem::geom::length(curve, 0.0, t[k]) - fractions[k] * total) <= lengthSlack);
    }
    CHECK(t.front() == 0.0);
    CHECK(t.back() == 3.0);
}

TEST_CASE("the approximation of a polyline with arcs", "[geom][polyline_bulge]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const PolylineCurve curve = sample(place);
    const double sag = 1e-3 * place.scale;
    const std::vector<double> t = fem::geom::tessellate(curve, sag);
    // The vertices are in it exactly, and the straight piece is one step.
    for (const double vertex : {0.0, 1.0, 2.0, 3.0}) {
        CHECK(std::ranges::count(t, vertex) == 1);
    }
    CHECK(std::ranges::is_sorted(t));
    const auto one = std::ranges::find(t, 1.0);
    CHECK(*std::next(one) == 2.0);
    // Each chord within the sag of the curve.
    for (std::size_t k = 0; k + 1 < t.size(); ++k) {
        const Vec3 a = curve.point(t[k]);
        const Vec3 b = curve.point(t[k + 1]);
        const Vec3 m = curve.point(0.5 * (t[k] + t[k + 1]));
        CHECK((m - 0.5 * (a + b)).norm() <= sag + place.slack());
    }
    // The half circle in steps of at most pi / 4, all equal.
    CHECK(std::ranges::count_if(t, [](double x) { return x > 0.0 && x < 1.0; }) >= 3);
}

TEST_CASE("the closest point of a polyline with arcs", "[geom][polyline_bulge]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const PolylineCurve curve = sample(place);
    const double tolerance = place.tolerance();
    const double slack = place.slack();

    SECTION("on the arcs, by the angle")
    {
        const auto below = fem::geom::closestPoint(curve, place.map(1, -3), tolerance);
        // The vertices far from the origin are rounded (see above).
        const double parameterSlack = 1e-12 + 10.0 * slack / place.scale;
        CHECK(std::abs(below.t - 0.5) <= parameterSlack);
        CHECK(near(below.point, place.map(1, -1), slack));
        CHECK(std::abs(below.distance - 2.0 * place.scale) <= slack);
        const auto above = fem::geom::closestPoint(curve, place.map(1, 5), tolerance);
        CHECK(std::abs(above.t - 2.5) <= parameterSlack);
    }
    SECTION("at the center of the half circle, the start wins")
    {
        // Every point of the half circle is as far, as is the vertex (2, 0).
        const auto c = fem::geom::closestPoint(curve, place.map(1, 0), tolerance);
        CHECK(c.t == 0.0);
        CHECK(c.point == curve.point(0.0));
    }
    SECTION("against the general path")
    {
        std::mt19937 random(2016);
        std::uniform_real_distribution<double> x(-1.0, 3.0);
        std::uniform_real_distribution<double> y(-2.0, 4.5);
        const Moved other = general(curve);
        for (int k = 0; k < 500; ++k) {
            const Vec3 p = place.map(x(random), y(random));
            const auto exact = fem::geom::closestPoint(curve, p, tolerance);
            const auto found = fem::geom::closestPoint(other, p, tolerance);
            INFO("p " << p.transpose());
            CHECK(std::abs(exact.distance - found.distance) <= tolerance);
            CHECK(near(curve.point(exact.t), exact.point, 10.0 * slack));
        }
    }
}

namespace {

// The exact path against the general one: the same crossings, to the
// convergence of the general path.
void compare(const Curve& a, const Curve& b, double tolerance, int& differ, int& crossings)
{
    const CurveIntersection exact = fem::geom::intersect(a, b, tolerance);
    const CurveIntersection other = fem::geom::intersect(general(a), general(b), tolerance);
    crossings += static_cast<int>(exact.crossings.size());
    bool same = exact.crossings.size() == other.crossings.size() &&
                exact.overlaps.size() == other.overlaps.size();
    for (std::size_t k = 0; same && k < exact.crossings.size(); ++k) {
        same = near(exact.crossings[k].point, other.crossings[k].point, 1e3 * tolerance) &&
               std::abs(exact.crossings[k].first - other.crossings[k].first) <= 1e-6 &&
               exact.crossings[k].firstAtEnd == other.crossings[k].firstAtEnd &&
               exact.crossings[k].secondAtEnd == other.crossings[k].secondAtEnd;
    }
    if (!same) {
        ++differ;
        UNSCOPED_INFO(exact.crossings.size() << " exact, " << other.crossings.size() << " general");
    }
}

} // namespace

TEST_CASE("the intersections of a polyline with arcs", "[geom][polyline_bulge]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const PolylineCurve curve = sample(place);
    const double tolerance = place.tolerance();
    const double slack = place.slack();

    // A crossing is placed within the tolerance, and the vertices are rounded:
    // its parameter within these of the exact one.
    const double parameterSlack = (tolerance + 10.0 * slack) / place.scale;

    SECTION("a line across the half circle")
    {
        const LineCurve line(place.map(-1, -0.5), place.map(3, -0.5));
        const CurveIntersection found = fem::geom::intersect(curve, line, tolerance);
        REQUIRE(found.crossings.size() == 2);
        const double dx = std::sqrt(0.75);
        CHECK(near(found.crossings[0].point, place.map(1 - dx, -0.5), 10.0 * slack + tolerance));
        CHECK(near(found.crossings[1].point, place.map(1 + dx, -0.5), 10.0 * slack + tolerance));
        // The parameters on the half circle: linear in the angle from pi.
        const double angle = std::atan2(0.5, dx); // below the chord
        CHECK(std::abs(found.crossings[0].first - angle / kPi) <= parameterSlack);
        CHECK(std::abs(found.crossings[1].first - (1.0 - angle / kPi)) <= parameterSlack);
        // The same with the line first.
        const CurveIntersection swapped = fem::geom::intersect(line, curve, tolerance);
        REQUIRE(swapped.crossings.size() == 2);
        CHECK(swapped.crossings[0].second == found.crossings[0].first);
    }
    SECTION("a circle on the quarter circle: the shared stretch")
    {
        const ArcCurve circle(place.map(1, 2), std::numbers::sqrt2 * place.scale, place.normal, 0.0,
                              2.0 * kPi);
        const CurveIntersection found = fem::geom::intersect(curve, circle, tolerance);
        REQUIRE(found.overlaps.size() == 1);
        CHECK(std::abs(found.overlaps[0].first.t0 - 2.0) <= 1e-9);
        CHECK(std::abs(found.overlaps[0].first.t1 - 3.0) <= 1e-9);
        // The circle crosses the straight piece at (2, 1) too (and again at
        // (2, 3), on the shared stretch); it misses the half circle.
        REQUIRE(found.crossings.size() == 1);
        CHECK(near(found.crossings[0].point, place.map(2, 1), 10.0 * slack + tolerance));
        CHECK(std::abs(found.crossings[0].first - (1.0 + 1.0 / 3.0)) <= parameterSlack);
    }
    SECTION("a line through a vertex between two pieces")
    {
        const LineCurve line(place.map(3, -1), place.map(1, 1));
        const CurveIntersection found = fem::geom::intersect(curve, line, tolerance);
        REQUIRE_FALSE(found.crossings.empty());
        // One point at the vertex, from both pieces; it is no end of the
        // polyline.
        REQUIRE(found.crossings.size() == 1);
        CHECK(std::abs(found.crossings[0].first - 1.0) <= 1e-9);
        CHECK_FALSE(found.crossings[0].firstAtEnd);
    }
    SECTION("where the polyline meets itself")
    {
        // Back from (2, 0) to (1, -2): across the half circle at (1.6, -0.8).
        const PolylineCurve back(place.map({{0, 0}, {2, 0}, {1, -2}}), false,
                                 std::vector<double>{1.0, 0.0}, place.normal);
        const CurveIntersection self = fem::geom::selfIntersections(back, tolerance);
        REQUIRE(self.crossings.size() == 1);
        CHECK(near(self.crossings[0].point, place.map(1.6, -0.8), 10.0 * slack + tolerance));
        CHECK(self.crossings[0].first < 1.0);
        CHECK(self.crossings[0].second > 1.0);
    }
    SECTION("against the general path, on random pairs")
    {
        std::mt19937 random(2016);
        std::uniform_real_distribution<double> unit(-1.0, 1.0);
        // One draw per statement: the order of the arguments of a call is
        // unspecified, and the compilers differ in it.
        const auto randomPair = [&] {
            const double x = 2.0 * unit(random);
            const double y = 2.0 * unit(random);
            return std::pair(x, y);
        };
        const auto randomPolyline = [&] {
            std::vector<std::pair<double, double>> xy;
            std::vector<double> bulges;
            for (int k = 0; k < 4; ++k) {
                xy.push_back(randomPair());
                bulges.push_back(k % 2 == 0 ? 1.5 * unit(random) : 0.0);
            }
            bulges.pop_back();
            return PolylineCurve(place.map(xy), false, bulges, place.normal);
        };
        int differ = 0;
        int crossings = 0;
        for (int k = 0; k < 300; ++k) {
            const PolylineCurve a = randomPolyline();
            const PolylineCurve b = randomPolyline();
            const auto [x0, y0] = randomPair();
            const auto [x1, y1] = randomPair();
            const LineCurve line(place.map(x0, y0), place.map(x1, y1));
            compare(a, b, tolerance, differ, crossings);
            compare(a, line, tolerance, differ, crossings);
        }
        INFO(crossings << " crossings");
        CHECK(differ == 0);
        CHECK(crossings > 300);
    }
}

TEST_CASE("a part of a polyline with arcs", "[geom][polyline_bulge]")
{
    const Placement place = GENERATE(from_range(placements()));
    INFO("offset " << place.offset.transpose() << ", scale " << place.scale);
    const PolylineCurve curve = sample(place);
    const std::unique_ptr<Curve> part = curve.piece(0.25, 2.5);
    CHECK(part->domain().t0 == 0.25);
    CHECK(part->domain().t1 == 2.5);
    for (const double t : {0.25, 0.4, 0.75, 1.0, 1.5, 2.0, 2.2, 2.5}) {
        INFO("t = " << t);
        CHECK(near(part->point(t), curve.point(t), 10.0 * place.slack()));
    }
    const double total = fem::geom::length(curve);
    CHECK(std::abs(fem::geom::length(*part) - fem::geom::length(curve, 0.25, 2.5)) <=
          1e-12 * total + 10.0 * place.slack());
}

TEST_CASE("a polyline without bulges is the polyline of the 015", "[geom][polyline_bulge]")
{
    const Placement place = GENERATE(from_range(placements()));
    const std::vector<Vec3> v = place.map({{0, 0}, {2, 0}, {2, 3}, {0, 3}});
    const PolylineCurve before(v, true);
    const PolylineCurve zeros(v, true, std::vector<double>{0.0, 0.0, 0.0, 0.0}, place.normal);
    CHECK_FALSE(zeros.hasArcs());
    CHECK(zeros.bulges().empty());
    for (int k = 0; k <= 40; ++k) {
        const double t = 0.1 * k;
        CHECK(zeros.point(t) == before.point(t));
        CHECK(zeros.derivatives(t).first == before.derivatives(t).first);
    }
    CHECK(fem::geom::length(zeros) == fem::geom::length(before));
    CHECK(fem::geom::tessellate(zeros, 1e-3) == fem::geom::tessellate(before, 1e-3));
    const Vec3 p = place.map(2.5, 1.0);
    CHECK(fem::geom::closestPoint(zeros, p, 1e-9).t == fem::geom::closestPoint(before, p, 1e-9).t);
    const LineCurve line(place.map(-1, 1), place.map(3, 2));
    const auto a = fem::geom::intersect(zeros, line, 1e-9);
    const auto b = fem::geom::intersect(before, line, 1e-9);
    REQUIRE(a.crossings.size() == b.crossings.size());
    for (std::size_t k = 0; k < a.crossings.size(); ++k) {
        CHECK(a.crossings[k].first == b.crossings[k].first);
        CHECK(a.crossings[k].point == b.crossings[k].point);
    }

    // The entity: no bulges and zero bulges give the same segments.
    const Entity plain{.id = EntityId{1}, .shape = PolylineEntity{.vertices = v, .closed = true}};
    const Entity zero{
        .id = EntityId{1},
        .shape = PolylineEntity{.vertices = v, .closed = true, .bulges = {0.0, 0.0, 0.0, 0.0}}};
    const auto s0 = fem::geom::segmentsOf(plain);
    const auto s1 = fem::geom::segmentsOf(zero);
    REQUIRE(s0.size() == 4);
    REQUIRE(s1.size() == 4);
    for (std::size_t k = 0; k < s0.size(); ++k) {
        CHECK(s0[k].a == s1[k].a);
        CHECK(s0[k].b == s1[k].b);
    }
}

TEST_CASE("the curve and the segments of a polyline entity with arcs", "[geom][polyline_bulge]")
{
    const std::vector<Vec3> v{Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 3, 0)};
    const Entity entity{.id = EntityId{7},
                        .shape =
                            PolylineEntity{.vertices = v, .closed = false, .bulges = {1.0, 0.0}}};
    const std::unique_ptr<Curve> curve = fem::geom::curveOf(entity);
    REQUIRE(curve->kind() == fem::geom::CurveKind::Polyline);
    const auto& polyline = static_cast<const PolylineCurve&>(*curve);
    CHECK(polyline.hasArcs());
    CHECK(std::abs(fem::geom::length(*curve) - (kPi + 3.0)) <= 1e-12);
    // The half circle in several segments, then the straight piece in one.
    const auto segments = fem::geom::segmentsOf(entity);
    REQUIRE(segments.size() >= 4);
    CHECK(segments.front().a == v[0]);
    CHECK(segments.back().a == v[1]);
    CHECK(segments.back().b == v[2]);
    CHECK(std::ranges::all_of(segments, [](const auto& s) { return s.entity == EntityId{7}; }));
    // The vertices stay the vertices.
    CHECK(fem::geom::verticesOf(entity) == v);
}

TEST_CASE("the polylines that cannot be made", "[geom][polyline_bulge]")
{
    const std::vector<Vec3> v{Vec3(0, 0, 0), Vec3(2, 0, 0), Vec3(2, 3, 0)};
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK_THROWS_AS(PolylineCurve(v, false, {1.0}), std::invalid_argument);
    CHECK_THROWS_AS(PolylineCurve(v, false, {1.0, nan}), std::invalid_argument);
    CHECK_THROWS_AS(PolylineCurve(v, false, {1.0, 0.0}, Vec3::Zero()), std::invalid_argument);
    // A closed polyline of two vertices does not close: one piece, the
    // second bulge left out.
    const PolylineCurve two({Vec3(0, 0, 0), Vec3(2, 0, 0)}, true, {1.0, 1.0});
    CHECK(two.pieceCount() == 1);
    CHECK(two.bulges().size() == 1);
    // A clockwise arc (bulge < 0) goes above the chord about +Z.
    const PolylineCurve above({Vec3(0, 0, 0), Vec3(2, 0, 0)}, false, {-1.0});
    CHECK((above.point(0.5) - Vec3(1, 1, 0)).norm() <= 1e-14);
}
