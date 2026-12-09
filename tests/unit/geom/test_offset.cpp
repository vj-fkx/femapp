#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>
#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <utility>
#include <variant>
#include <vector>

// Feature 017 (design §5.3; REQ-017-10 to 13, NFR-017-01): the offset.

namespace {

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::OffsetError;
using fem::geom::Vec3;

Entity make(EntityShape shape)
{
    return Entity{.id = EntityId{1}, .shape = std::move(shape)};
}

// The one shape of a result.
template <typename Shape, typename Result>
Shape onlyShape(const Result& result)
{
    REQUIRE(result.has_value());
    const std::vector<EntityShape> shapes = result.value_or(std::vector<EntityShape>{});
    REQUIRE(shapes.size() == 1);
    REQUIRE(std::holds_alternative<Shape>(shapes.front()));
    return std::get<Shape>(shapes.front());
}

// The distance from x to the infinite line through a and b.
double toLine(const Vec3& a, const Vec3& b, const Vec3& x)
{
    const Vec3 u = (b - a).normalized();
    const Vec3 r = x - a;
    return (r - r.dot(u) * u).norm();
}

} // namespace

TEST_CASE("the offset of a line is the parallel in its plane with the side", "[geom][offset]")
{
    // NFR-017-01: also far from the origin and scaled.
    const double far = GENERATE(0.0, 1e6);
    const double scale = GENERATE(1.0, 1e-3, 1e3);
    const Vec3 at(far, -far, far);
    const double tol = 1e-9 * scale * (1.0 + far / scale);
    INFO("at " << far << ", scale " << scale);

    SECTION("in the plane XY")
    {
        const Entity line = make(LineEntity{.start = at, .end = at + scale * Vec3(10, 0, 0)});
        const auto up = onlyShape<LineEntity>(
            fem::geom::offsetOf(line, 2.0 * scale, at + scale * Vec3(3, 5, 0), tol));
        CHECK((up.start - (at + scale * Vec3(0, 2, 0))).norm() <= tol);
        CHECK((up.end - (at + scale * Vec3(10, 2, 0))).norm() <= tol);
        // The side below the plane: the parallel goes down.
        const auto down = onlyShape<LineEntity>(
            fem::geom::offsetOf(line, 2.0 * scale, at + scale * Vec3(3, 0, -4), tol));
        CHECK((down.start - (at + scale * Vec3(0, 0, -2))).norm() <= tol);
        CHECK((down.end - (at + scale * Vec3(10, 0, -2))).norm() <= tol);
    }
    SECTION("a line in 3D")
    {
        const Vec3 a = at + scale * Vec3(1, 2, 3);
        const Vec3 b = at + scale * Vec3(3, 4, 7);
        const Vec3 side = at + scale * Vec3(-2, 5, 1);
        const double d = 1.5 * scale;
        const auto out = onlyShape<LineEntity>(
            fem::geom::offsetOf(make(LineEntity{.start = a, .end = b}), d, side, tol));
        // Parallel, at d, in the plane of the line and the side, toward it.
        CHECK(((out.end - out.start) - (b - a)).norm() <= tol);
        CHECK(std::abs(toLine(a, b, out.start) - d) <= tol);
        const Vec3 shift = out.start - a;
        CHECK(std::abs(shift.dot((b - a).normalized())) <= tol);
        const Vec3 normal = (b - a).cross(side - a).normalized();
        CHECK(std::abs(shift.dot(normal)) <= tol);
        CHECK(shift.dot(side - a) > 0.0);
    }
}

TEST_CASE("the offset of an arc or a circle is concentric", "[geom][offset]")
{
    const double far = GENERATE(0.0, 1e6);
    const Vec3 c(far, far, -far);
    const double tol = 1e-9 * (1.0 + far);
    const Vec3 tilted = Vec3(1, -2, 2).normalized();
    const fem::geom::PlaneFrame frame = fem::geom::planeFrame(tilted);
    const Entity circle = make(CircleEntity{.center = c, .radius = 2.0, .normal = tilted});
    const Entity arc = make(ArcEntity{
        .center = c, .radius = 2.0, .normal = tilted, .startAngle = 0.5, .endAngle = 2.0});
    INFO("at " << far);

    // Outside and inside, the side also off the plane (it is projected).
    const Vec3 outside = c + 3.0 * frame.x + 5.0 * tilted;
    const Vec3 inside = c + 0.5 * frame.y - 4.0 * tilted;
    const auto bigger = onlyShape<CircleEntity>(fem::geom::offsetOf(circle, 0.75, outside, tol));
    CHECK(std::abs(bigger.radius - 2.75) <= tol);
    CHECK((bigger.center - c).norm() <= tol);
    CHECK((bigger.normal - tilted).norm() <= tol);
    const auto smaller = onlyShape<CircleEntity>(fem::geom::offsetOf(circle, 0.75, inside, tol));
    CHECK(std::abs(smaller.radius - 1.25) <= tol);

    const auto arcOut = onlyShape<ArcEntity>(fem::geom::offsetOf(arc, 0.75, outside, tol));
    CHECK(std::abs(arcOut.radius - 2.75) <= tol);
    CHECK(arcOut.startAngle == 0.5);
    CHECK(arcOut.endAngle == 2.0);
    const auto arcIn = onlyShape<ArcEntity>(fem::geom::offsetOf(arc, 0.75, inside, tol));
    CHECK(std::abs(arcIn.radius - 1.25) <= tol);

    SECTION("inside by the radius or more, it vanishes")
    {
        CHECK(fem::geom::offsetOf(circle, 2.0, inside, tol).error() == OffsetError::Vanishes);
        CHECK(fem::geom::offsetOf(arc, 2.5, inside, tol).error() == OffsetError::Vanishes);
        CHECK(fem::geom::offsetOf(circle, 2.5, outside, tol).has_value());
    }
    SECTION("a side on the circle")
    {
        CHECK(fem::geom::offsetOf(circle, 1.0, c + 2.0 * frame.y + tilted, tol).error() ==
              OffsetError::OnTheCurve);
    }
}

TEST_CASE("the offset refuses", "[geom][offset]")
{
    const double tol = 1e-9;
    const Entity line = make(LineEntity{.start = Vec3::Zero(), .end = Vec3(10, 0, 0)});
    SECTION("a distance of zero")
    {
        CHECK(fem::geom::offsetOf(line, 0.0, Vec3(0, 1, 0), tol).error() ==
              OffsetError::ZeroDistance);
        CHECK(fem::geom::offsetOf(line, 1e-12, Vec3(0, 1, 0), tol).error() ==
              OffsetError::ZeroDistance);
        CHECK(fem::geom::offsetOf(line, -1.0, Vec3(0, 1, 0), tol).error() ==
              OffsetError::ZeroDistance);
        CHECK(fem::geom::offsetOf(line, std::nan(""), Vec3(0, 1, 0), tol).error() ==
              OffsetError::ZeroDistance);
    }
    SECTION("a side on the line, also beyond its ends")
    {
        CHECK(fem::geom::offsetOf(line, 1.0, Vec3(4, 0, 0), tol).error() ==
              OffsetError::OnTheCurve);
        CHECK(fem::geom::offsetOf(line, 1.0, Vec3(-5, 0, 0), tol).error() ==
              OffsetError::OnTheCurve);
    }
    SECTION("a point, and a line without length")
    {
        CHECK(
            fem::geom::offsetOf(make(fem::geom::PointEntity{}), 1.0, Vec3(0, 1, 0), tol).error() ==
            OffsetError::Vanishes);
        CHECK(fem::geom::offsetOf(make(LineEntity{.start = Vec3(1, 1, 1), .end = Vec3(1, 1, 1)}),
                                  1.0, Vec3(0, 1, 0), tol)
                  .error() == OffsetError::Vanishes);
    }
}

TEST_CASE("the offset through a point passes through it", "[geom][offset]")
{
    const double tol = 1e-9;
    SECTION("a line, also in 3D")
    {
        const Entity flat = make(LineEntity{.start = Vec3::Zero(), .end = Vec3(10, 0, 0)});
        const auto out = onlyShape<LineEntity>(fem::geom::offsetThrough(flat, Vec3(13, 5, 0), tol));
        CHECK((out.start - Vec3(0, 5, 0)).norm() <= tol);
        CHECK((out.end - Vec3(10, 5, 0)).norm() <= tol);

        const Vec3 a(1, 2, 3);
        const Vec3 b(3, 4, 7);
        const Vec3 through(-2, 5, 1);
        const auto skew = onlyShape<LineEntity>(
            fem::geom::offsetThrough(make(LineEntity{.start = a, .end = b}), through, tol));
        CHECK(toLine(skew.start, skew.end, through) <= tol);
        CHECK(((skew.end - skew.start) - (b - a)).norm() <= tol);
    }
    SECTION("a circle, outward and inward, by the point projected on its plane")
    {
        const Entity circle =
            make(CircleEntity{.center = Vec3::Zero(), .radius = 1.0, .normal = Vec3::UnitZ()});
        CHECK(std::abs(onlyShape<CircleEntity>(fem::geom::offsetThrough(circle, Vec3(0, 3, 7), tol))
                           .radius -
                       3.0) <= tol);
        CHECK(std::abs(onlyShape<CircleEntity>(
                           fem::geom::offsetThrough(circle, Vec3(0.24, 0.32, 0), tol))
                           .radius -
                       0.4) <= tol);
    }
    SECTION("a point on the curve")
    {
        const Entity arc = make(ArcEntity{.center = Vec3::Zero(),
                                          .radius = 1.0,
                                          .normal = Vec3::UnitZ(),
                                          .startAngle = 0.0,
                                          .endAngle = 1.0});
        CHECK(fem::geom::offsetThrough(arc, Vec3(0, -1, 2), tol).error() ==
              OffsetError::OnTheCurve);
        const Entity line = make(LineEntity{.start = Vec3::Zero(), .end = Vec3(10, 0, 0)});
        CHECK(fem::geom::offsetThrough(line, Vec3(20, 0, 0), tol).error() ==
              OffsetError::OnTheCurve);
    }
}

// T11: the offset of polylines (design §5.3; REQ-017-11, 13, NFR-017-01).

namespace {

using fem::geom::PolylineEntity;

// A polyline drawn in the plane (x, y) of `frame`, placed at `at`.
struct Placement
{
    Vec3 at = Vec3::Zero();
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();

    [[nodiscard]] Vec3 operator()(double x, double y) const
    {
        return at + rotation * Vec3(x, y, 0.0);
    }
    [[nodiscard]] PolylineEntity polyline(const std::vector<std::pair<double, double>>& points,
                                          bool closed, std::vector<double> bulges = {}) const
    {
        PolylineEntity out{.vertices = {},
                           .closed = closed,
                           .bulges = std::move(bulges),
                           .normal = rotation * Vec3::UnitZ()};
        for (const auto& [x, y] : points) {
            out.vertices.push_back((*this)(x, y));
        }
        return out;
    }
};

// The vertices and bulges of `actual` are those of `expected`, a closed
// one from any of its vertices on.
void requireSame(const PolylineEntity& actual, const PolylineEntity& expected, double eps)
{
    REQUIRE(actual.closed == expected.closed);
    REQUIRE(actual.vertices.size() == expected.vertices.size());
    const std::size_t n = expected.vertices.size();
    std::size_t shift = 0;
    if (expected.closed) {
        while (shift < n && (actual.vertices[shift] - expected.vertices[0]).norm() > eps) {
            ++shift;
        }
        REQUIRE(shift < n);
    }
    const auto bulge = [](const PolylineEntity& p, std::size_t k) {
        return k < p.bulges.size() ? p.bulges[k] : 0.0;
    };
    const std::size_t pieces = expected.closed ? n : n - 1;
    for (std::size_t k = 0; k < n; ++k) {
        const std::size_t j = (k + shift) % n;
        INFO("vertex " << k);
        CHECK((actual.vertices[j] - expected.vertices[k]).norm() <= eps);
        if (k < pieces) {
            CHECK(std::abs(bulge(actual, j) - bulge(expected, k)) <= 1e-9);
        }
    }
}

template <typename Result>
std::vector<PolylineEntity> polylines(const Result& result)
{
    REQUIRE(result.has_value());
    std::vector<PolylineEntity> out;
    for (const EntityShape& shape : result.value_or(std::vector<EntityShape>{})) {
        REQUIRE(std::holds_alternative<PolylineEntity>(shape));
        out.push_back(std::get<PolylineEntity>(shape));
    }
    return out;
}

} // namespace

TEST_CASE("the offset of a polyline has sharp convex corners and trimmed concave ones",
          "[geom][offset]")
{
    // NFR-017-01: also in a tilted plane, far from the origin.
    const double far = GENERATE(0.0, 1e6);
    const Placement place{.at = Vec3(far, -far, far),
                          .rotation = far == 0.0 ? Eigen::Matrix3d::Identity()
                                                 : Eigen::Matrix3d(Eigen::AngleAxisd(
                                                       0.7, Vec3(1.0, 2.0, 3.0).normalized()))};
    const double tol = 1e-9 * (1.0 + far);
    const double eps = 1e-9 * (10.0 + far);
    INFO("at " << far);

    const Entity el = make(place.polyline({{0, 0}, {10, 0}, {10, 10}}, false));
    // Outside: the corner goes out to (11, -1).
    requireSame(polylines(offsetOf(el, 1.0, place(5, -3), tol)).at(0),
                place.polyline({{0, -1}, {11, -1}, {11, 10}}, false), eps);
    // Inside: the two pieces end where they cross.
    requireSame(polylines(offsetOf(el, 1.0, place(5, 3), tol)).at(0),
                place.polyline({{0, 1}, {9, 1}, {9, 10}}, false), eps);

    const Entity square = make(place.polyline({{0, 0}, {10, 0}, {10, 10}, {0, 10}}, true));
    requireSame(polylines(offsetOf(square, 1.0, place(5, -3), tol)).at(0),
                place.polyline({{-1, -1}, {11, -1}, {11, 11}, {-1, 11}}, true), eps);
    requireSame(polylines(offsetOf(square, 1.0, place(5, 3), tol)).at(0),
                place.polyline({{1, 1}, {9, 1}, {9, 9}, {1, 9}}, true), eps);
    // Through a point at 2 inside.
    requireSame(polylines(offsetThrough(square, place(5, 2), tol)).at(0),
                place.polyline({{2, 2}, {8, 2}, {8, 8}, {2, 8}}, true), eps);
}

TEST_CASE("the offset of a polyline with arcs keeps them concentric", "[geom][offset]")
{
    const Placement place;
    const double tol = 1e-9;
    const double eps = 1e-9;

    // A slot: a half circle of radius 2 about (10, 2) between two lines.
    const Entity slot = make(place.polyline({{0, 0}, {10, 0}, {10, 4}, {0, 4}}, false, {0, 1, 0}));
    requireSame(polylines(offsetOf(slot, 1.0, place(5, -3), tol)).at(0),
                place.polyline({{0, -1}, {10, -1}, {10, 5}, {0, 5}}, false, {0, 1, 0}), eps);
    requireSame(polylines(offsetOf(slot, 1.0, place(5, 1), tol)).at(0),
                place.polyline({{0, 1}, {10, 1}, {10, 3}, {0, 3}}, false, {0, 1, 0}), eps);
    // Inside by 3 the arc and the lines all come nearer than 3 to the slot.
    CHECK(offsetOf(slot, 3.0, place(5, 1), tol).error() == OffsetError::Vanishes);

    // An L with a fillet of radius 1 about (9, 1).
    const double fillet = std::tan(std::numbers::pi / 8.0);
    const Entity el =
        make(place.polyline({{0, 0}, {9, 0}, {10, 1}, {10, 10}}, false, {0, fillet, 0}));
    // Outside the fillet grows to radius 3.
    requireSame(polylines(offsetOf(el, 2.0, place(5, -3), tol)).at(0),
                place.polyline({{0, -2}, {9, -2}, {12, 1}, {12, 10}}, false, {0, fillet, 0}), eps);
    // Inside it vanishes, and the lines meet at a sharp corner.
    requireSame(polylines(offsetOf(el, 2.0, place(5, 3), tol)).at(0),
                place.polyline({{0, 2}, {8, 2}, {8, 10}}, false), eps);
    // A turn back: the parallels never meet, so an arc of radius 1 about
    // the corner (10, 0) joins them round the outside.
    const Entity back = make(place.polyline({{0, 0}, {10, 0}, {5, 0}}, false));
    requireSame(polylines(offsetOf(back, 1.0, place(2, 1), tol)).at(0),
                place.polyline({{0, 1}, {10, 1}, {10, -1}, {5, -1}}, false, {0, -1, 0}), eps);
}

TEST_CASE("a closed concave polyline can split in two", "[geom][offset]")
{
    const Placement place;
    // Two 10 x 10 squares joined by a neck 2 wide.
    const Entity dumbbell = make(place.polyline({{0, 0},
                                                 {10, 0},
                                                 {10, 4},
                                                 {14, 4},
                                                 {14, 0},
                                                 {24, 0},
                                                 {24, 10},
                                                 {14, 10},
                                                 {14, 6},
                                                 {10, 6},
                                                 {10, 10},
                                                 {0, 10}},
                                                true));
    const std::vector<PolylineEntity> out = polylines(offsetOf(dumbbell, 1.5, place(5, 5), 1e-9));
    REQUIRE(out.size() == 2);
    const PolylineEntity left =
        place.polyline({{1.5, 1.5}, {8.5, 1.5}, {8.5, 8.5}, {1.5, 8.5}}, true);
    const PolylineEntity right =
        place.polyline({{15.5, 1.5}, {22.5, 1.5}, {22.5, 8.5}, {15.5, 8.5}}, true);
    const bool leftFirst = out[0].vertices[0].x() < 12.0;
    requireSame(out[leftFirst ? 0 : 1], left, 1e-9);
    requireSame(out[leftFirst ? 1 : 0], right, 1e-9);
    // Outside the neck closes over: one polyline.
    CHECK(polylines(offsetOf(dumbbell, 1.5, place(5, -3), 1e-9)).size() == 1);
}

TEST_CASE("the offset of a polyline refuses", "[geom][offset]")
{
    const Placement place;
    const double tol = 1e-9;
    // A square of 2 inside by more than 1 vanishes.
    const Entity small = make(place.polyline({{0, 0}, {2, 0}, {2, 2}, {0, 2}}, true));
    CHECK(offsetOf(small, 1.5, place(1, 1), tol).error() == OffsetError::Vanishes);
    // Out of a plane.
    PolylineEntity twisted = place.polyline({{0, 0}, {10, 0}, {10, 10}, {0, 10}}, false);
    twisted.vertices[3].z() = 1.0;
    CHECK(offsetOf(make(twisted), 1.0, Vec3(5, 5, 0), tol).error() == OffsetError::NotPlanar);
    // An arc piece with vertices off the plane of the normal.
    PolylineEntity bent = place.polyline({{0, 0}, {10, 0}, {10, 10}}, false, {0.5, 0});
    bent.vertices[2].z() = 1.0;
    CHECK(offsetOf(make(bent), 1.0, Vec3(5, 5, 0), tol).error() == OffsetError::NotPlanar);
    // The side on the polyline.
    const Entity el = make(place.polyline({{0, 0}, {10, 0}, {10, 10}}, false));
    CHECK(offsetOf(el, 1.0, place(4, 0), tol).error() == OffsetError::OnTheCurve);
    CHECK(offsetThrough(el, place(10, 3), tol).error() == OffsetError::OnTheCurve);
    // All the vertices on one point.
    const Entity dot = make(place.polyline({{1, 1}, {1, 1}}, false));
    CHECK(offsetOf(dot, 1.0, place(4, 0), tol).error() == OffsetError::Vanishes);
}

TEST_CASE("the offset of collinear vertices is in the plane with the side", "[geom][offset]")
{
    const Entity line = make(PolylineEntity{
        .vertices = {Vec3(0, 0, 0), Vec3(4, 4, 4), Vec3(10, 10, 10)}, .closed = false});
    const Vec3 side(0, 0, 6); // across: (-2, -2, 4) from (2, 2, 2)
    const Vec3 shift = Vec3(-2, -2, 4).normalized() * 3.0;
    requireSame(polylines(offsetOf(line, 3.0, side, 1e-9)).at(0),
                PolylineEntity{.vertices = {shift, Vec3(10, 10, 10) + shift}, .closed = false},
                1e-9);
}

TEST_CASE("every point of the offset of random polylines is at the distance", "[geom][offset]")
{
    // REQ-017-11: each point of the result is at least d from the
    // original, and on the parallel at d of one of its pieces or on the
    // circle of radius d about one of its vertices.
    std::mt19937 random(20261209);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    int kept = 0;
    for (int trial = 0; trial < 200; ++trial) {
        const auto count = 2 + static_cast<std::size_t>(unit(random) * 6.0);
        PolylineEntity polyline{.vertices = {}, .closed = count >= 3 && unit(random) < 0.4};
        for (std::size_t k = 0; k < count; ++k) {
            polyline.vertices.emplace_back(10.0 * unit(random), 10.0 * unit(random), 0.0);
            polyline.bulges.push_back(unit(random) < 0.5 ? 3.0 * unit(random) - 1.5 : 0.0);
        }
        if (!polyline.closed) {
            polyline.bulges.pop_back();
        }
        const double d = 0.1 + 2.9 * unit(random);
        const Vec3 side(14.0 * unit(random) - 2.0, 14.0 * unit(random) - 2.0, 0.0);
        INFO("trial " << trial);
        const Entity original = make(polyline);
        const auto result = offsetOf(original, d, side, 1e-9);
        if (!result) {
            continue;
        }
        ++kept;
        const std::unique_ptr<fem::geom::Curve> source = fem::geom::curveOf(original);
        const auto& sourcePolyline = static_cast<const fem::geom::PolylineCurve&>(*source);
        const auto onParallel = [&](const Vec3& p) {
            double best = std::numeric_limits<double>::infinity();
            for (std::size_t k = 0; k < sourcePolyline.pieceCount(); ++k) {
                if (sourcePolyline.straight(k)) {
                    const fem::geom::LineCurve piece = sourcePolyline.pieceAt(k);
                    best = std::min(best, std::abs(toLine(piece.start(), piece.end(), p) - d));
                } else {
                    const fem::geom::ArcCurve& arc = sourcePolyline.arcAt(k);
                    best = std::min(
                        best, std::abs(std::abs((p - arc.center()).norm() - arc.radius()) - d));
                }
            }
            for (const Vec3& v : sourcePolyline.vertices()) {
                best = std::min(best, std::abs((p - v).norm() - d));
            }
            return best;
        };
        for (const EntityShape& shape : result.value_or(std::vector<EntityShape>{})) {
            const std::unique_ptr<fem::geom::Curve> curve = fem::geom::curveOf(make(shape));
            const std::vector<double> ts = fem::geom::tessellate(*curve, 1e-3);
            for (std::size_t i = 0; i + 1 < ts.size(); ++i) {
                for (const double f : {0.0, 0.5}) {
                    const Vec3 p = curve->point(ts[i] + f * (ts[i + 1] - ts[i]));
                    INFO("point " << p.transpose());
                    REQUIRE(fem::geom::closestPoint(*source, p, 1e-9).distance >= d - 1e-6);
                    REQUIRE(onParallel(p) <= 1e-6);
                }
            }
        }
    }
    CHECK(kept >= 150);
}

namespace {

using fem::geom::EllipseEntity;
using fem::geom::SplineEntity;

// The points of a curve at kDense equal steps of its domain, and the
// longest step between them.
constexpr int kDense = 1000;
struct Dense
{
    std::vector<double> ts;
    std::vector<double> x, y, z;
    double step = 0.0;
};
Dense dense(const fem::geom::Curve& curve)
{
    Dense out;
    const fem::geom::Interval domain = curve.domain();
    Vec3 last = curve.point(domain.t0);
    for (int i = 0; i <= kDense; ++i) {
        out.ts.push_back(domain.t0 + (domain.t1 - domain.t0) * i / kDense);
        const Vec3 p = curve.point(out.ts.back());
        out.x.push_back(p.x());
        out.y.push_back(p.y());
        out.z.push_back(p.z());
        out.step = std::max(out.step, (p - last).norm());
        last = p;
    }
    return out;
}

// The distance from `p` to `curve`: each least of the distances to its
// dense points (within a step of the nearest), refined by golden section
// between the points on either side.
double nearDistance(const fem::geom::Curve& curve, const Dense& at, const Vec3& p)
{
    const std::size_t count = at.ts.size();
    std::vector<double> d(count);
    double least = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < count; ++i) {
        const double dx = at.x[i] - p.x();
        const double dy = at.y[i] - p.y();
        const double dz = at.z[i] - p.z();
        d[i] = std::sqrt(dx * dx + dy * dy + dz * dz);
        least = std::min(least, d[i]);
    }
    const auto far = [&](double t) { return (curve.point(t) - p).norm(); };
    const double golden = (std::sqrt(5.0) - 1.0) / 2.0;
    double best = least;
    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t before = i == 0 ? 0 : i - 1;
        const std::size_t after = std::min(i + 1, count - 1);
        if (d[i] > least + at.step || d[i] > d[before] || d[i] > d[after]) {
            continue;
        }
        double lo = at.ts[before];
        double hi = at.ts[after];
        for (int k = 0; k < 40; ++k) {
            const double t1 = hi - golden * (hi - lo);
            const double t2 = lo + golden * (hi - lo);
            if (far(t1) <= far(t2)) {
                hi = t2;
            } else {
                lo = t1;
            }
        }
        best = std::min(best, far((lo + hi) / 2.0));
    }
    return best;
}

// NFR-017-02: the spline `out` and the exact parallel of `original` (at
// `distance` to the left of its tangent about `normal` when `sign` is +1,
// to the right when -1) within 1e-6 of the diagonal of the parallel, both
// ways, at dense points; and the spline in the plane of `normal`.
void requireNearParallel(const Entity& original, const SplineEntity& out, const Vec3& normal,
                         int sign, double distance)
{
    const std::unique_ptr<fem::geom::Curve> exact = fem::geom::curveOf(original);
    const std::unique_ptr<fem::geom::Curve> approx = fem::geom::curveOf(make(out));
    REQUIRE(approx->closed() == exact->closed());
    const Dense exactAt = dense(*exact);
    const Dense approxAt = dense(*approx);
    std::vector<Vec3> parallel;
    Eigen::AlignedBox3d box;
    for (const double t : exactAt.ts) {
        const fem::geom::CurveDerivatives d = exact->derivatives(t);
        parallel.emplace_back(d.point + sign * distance * normal.cross(d.first).normalized());
        box.extend(parallel.back());
    }
    const double limit = 1e-6 * box.diagonal().norm();
    double worst = 0.0;
    for (const Vec3& p : parallel) {
        worst = std::max(worst, nearDistance(*approx, approxAt, p));
    }
    const Vec3 origin = exact->point(exactAt.ts.front());
    for (const double t : approxAt.ts) {
        const Vec3 s = approx->point(t);
        worst = std::max(worst, std::abs(nearDistance(*exact, exactAt, s) - distance));
        worst = std::max(worst, std::abs((s - origin).dot(normal)));
    }
    INFO("worst " << worst << ", limit " << limit);
    CHECK(worst <= limit);
}

// The spline through `points` (in XY) moved by `place`.
SplineEntity splineThrough(const std::vector<Vec3>& points, bool closed,
                           const Eigen::Isometry3d& place)
{
    const auto spline = fem::geom::splineThroughPoints(points, closed, 1e-9);
    REQUIRE(spline.has_value());
    SplineEntity out = spline.value_or(SplineEntity{});
    for (Vec3& p : out.controlPoints) {
        p = place * p;
    }
    for (Vec3& p : out.fitPoints) {
        p = place * p;
    }
    return out;
}

} // namespace

TEST_CASE("the offset of an ellipse is a spline near the exact parallel", "[geom][offset]")
{
    // REQ-017-12, NFR-017-02, also in a tilted plane far from the origin.
    const double far = GENERATE(0.0, 1e6);
    const Eigen::Isometry3d place =
        Eigen::Translation3d(far, -far, far) * Eigen::AngleAxisd(0.7, Vec3(1, 2, 3).normalized());
    const double tol = 1e-9 * (1.0 + far);
    const Vec3 normal = place.linear() * Vec3::UnitZ();
    INFO("at " << far);

    SECTION("a full ellipse, outward and inward, the side off its plane")
    {
        const Entity ellipse = make(EllipseEntity{.center = place * Vec3::Zero(),
                                                  .majorAxis = place.linear() * Vec3(10, 0, 0),
                                                  .ratio = 0.4,
                                                  .normal = normal});
        // The counterclockwise ellipse: outside is to the right.
        const auto out =
            onlyShape<SplineEntity>(fem::geom::offsetOf(ellipse, 1.5, place * Vec3(0, 7, 3), tol));
        CHECK(out.closed);
        requireNearParallel(ellipse, out, normal, -1, 1.5);
        // The least radius inside is 4^2 / 10 = 1.6.
        const auto in = onlyShape<SplineEntity>(
            fem::geom::offsetOf(ellipse, 1.5, place * Vec3(1, 0.5, -3), tol));
        requireNearParallel(ellipse, in, normal, 1, 1.5);
        CHECK(fem::geom::offsetOf(ellipse, 1.7, place * Vec3(1, 0.5, -3), tol).error() ==
              OffsetError::Vanishes);
    }
    SECTION("an arc of an ellipse stays open")
    {
        const Entity arc = make(EllipseEntity{.center = place * Vec3::Zero(),
                                              .majorAxis = place.linear() * Vec3(8, 0, 0),
                                              .ratio = 0.5,
                                              .normal = normal,
                                              .startParameter = 0.3,
                                              .endParameter = 2.5});
        const auto out =
            onlyShape<SplineEntity>(fem::geom::offsetOf(arc, 0.75, place * Vec3(0, 6, 0), tol));
        CHECK_FALSE(out.closed);
        requireNearParallel(arc, out, normal, -1, 0.75);
    }
    SECTION("a thin ellipse")
    {
        // The least radius of curvature is 0.5^2 / 10 = 0.025.
        const Entity thin = make(EllipseEntity{.center = place * Vec3::Zero(),
                                               .majorAxis = place.linear() * Vec3(10, 0, 0),
                                               .ratio = 0.05,
                                               .normal = normal});
        const auto out =
            onlyShape<SplineEntity>(fem::geom::offsetOf(thin, 0.3, place * Vec3(0, 2, 0), tol));
        requireNearParallel(thin, out, normal, -1, 0.3);
        const auto in =
            onlyShape<SplineEntity>(fem::geom::offsetOf(thin, 0.02, place * Vec3(0, 0.1, 0), tol));
        requireNearParallel(thin, in, normal, 1, 0.02);
        CHECK(fem::geom::offsetOf(thin, 0.03, place * Vec3(0, 0.1, 0), tol).error() ==
              OffsetError::Vanishes);
    }
    SECTION("through a point")
    {
        const Entity ellipse = make(EllipseEntity{.center = place * Vec3::Zero(),
                                                  .majorAxis = place.linear() * Vec3(5, 0, 0),
                                                  .ratio = 0.6,
                                                  .normal = normal});
        const Vec3 through = place * Vec3(0, 4.5, 0);
        const auto out = onlyShape<SplineEntity>(fem::geom::offsetThrough(ellipse, through, tol));
        requireNearParallel(ellipse, out, normal, -1, 1.5);
    }
}

TEST_CASE("the offset of a spline is a spline near the exact parallel", "[geom][offset]")
{
    // REQ-017-12, NFR-017-02.
    const Eigen::Isometry3d place =
        Eigen::Translation3d(3, -2, 5) * Eigen::AngleAxisd(-1.1, Vec3(2, -1, 1).normalized());
    const double tol = 1e-9;
    const Vec3 normal = place.linear() * Vec3::UnitZ();

    SECTION("open, on both sides")
    {
        const Entity wave = make(splineThrough(
            {Vec3(0, 0, 0), Vec3(3, 2, 0), Vec3(6, -1, 0), Vec3(9, 1.5, 0), Vec3(12, 0, 0)}, false,
            place));
        const auto up =
            onlyShape<SplineEntity>(fem::geom::offsetOf(wave, 0.4, place * Vec3(6, 3, 0), tol));
        CHECK_FALSE(up.closed);
        requireNearParallel(wave, up, normal, 1, 0.4);
        const auto down =
            onlyShape<SplineEntity>(fem::geom::offsetOf(wave, 0.4, place * Vec3(6, -4, 2), tol));
        requireNearParallel(wave, down, normal, -1, 0.4);
    }
    SECTION("closed")
    {
        const Entity blob = make(splineThrough(
            {Vec3(0, 0, 0), Vec3(6, -1, 0), Vec3(9, 3, 0), Vec3(5, 7, 0), Vec3(-1, 5, 0)}, true,
            place));
        const auto out =
            onlyShape<SplineEntity>(fem::geom::offsetOf(blob, 1.0, place * Vec3(20, 3, 0), tol));
        CHECK(out.closed);
        requireNearParallel(blob, out, normal, -1, 1.0);
        const auto in =
            onlyShape<SplineEntity>(fem::geom::offsetOf(blob, 0.5, place * Vec3(4, 3, 0), tol));
        requireNearParallel(blob, in, normal, 1, 0.5);
    }
    SECTION("refusals")
    {
        const Entity bend = make(splineThrough({Vec3(0, 0, 0), Vec3(1, 1, 0), Vec3(2, 0, 0)}, false,
                                               Eigen::Isometry3d::Identity()));
        // The sharp turn at (1, 1) has a radius far less than 1 inside.
        CHECK(fem::geom::offsetOf(bend, 1.0, Vec3(1, 0, 0), tol).error() == OffsetError::Vanishes);
        CHECK(fem::geom::offsetOf(bend, 0.1, Vec3(1, 1, 0), tol).error() ==
              OffsetError::OnTheCurve);
        SplineEntity twisted =
            splineThrough({Vec3(0, 0, 0), Vec3(1, 1, 0), Vec3(2, 0, 0), Vec3(3, 1, 0)}, false,
                          Eigen::Isometry3d::Identity());
        twisted.controlPoints.back().z() = 0.5;
        CHECK(fem::geom::offsetOf(make(twisted), 0.1, Vec3(1, 2, 0), tol).error() ==
              OffsetError::NotPlanar);
        // A corner (degree 1): the parallel jumps there, and the samples
        // reach the limit of 2^14.
        const auto corner = fem::geom::splineControlPoints(
            std::vector<Vec3>{Vec3(0, 0, 0), Vec3(5, 5, 0), Vec3(10, 0, 0)}, 1, false, tol);
        REQUIRE(corner.has_value());
        CHECK(fem::geom::offsetOf(make(corner.value_or(SplineEntity{})), 0.5, Vec3(5, 7, 0), tol)
                  .error() == OffsetError::Vanishes);
    }
}
