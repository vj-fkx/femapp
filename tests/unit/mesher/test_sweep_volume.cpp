// Feature 026: a sweep as a volume (REQ-026-13, 15).

#include "detail/sweep_volume.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/geom/sweep.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <random>
#include <utility>
#include <vector>

namespace {

using Catch::Matchers::WithinAbs;
using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::EdgeShape;
using fem::geom::EllipseEntity;
using fem::geom::LineEntity;
using fem::geom::RegionEdge;
using fem::geom::RegionEntity;
using fem::geom::RegionLoop;
using fem::geom::SplineEntity;
using fem::geom::SweepKind;
using fem::geom::SweepShape;
using fem::geom::Vec3;
using fem::mesher::detail::FaceId;
using fem::mesher::detail::PointPlace;
using fem::mesher::detail::sameFace;
using fem::mesher::detail::SweepVolume;

constexpr double kPi = std::numbers::pi;
constexpr double kTol = 1e-8;
constexpr FaceId kStart{.kind = FaceId::Kind::Start};
constexpr FaceId kEnd{.kind = FaceId::Kind::End};

FaceId wall(int edge, int loop = 0)
{
    return {.kind = FaceId::Kind::Wall, .loop = loop, .edge = edge};
}

RegionLoop polygon(const std::vector<Vec3>& points)
{
    RegionLoop loop;
    for (std::size_t k = 0; k < points.size(); ++k) {
        loop.push_back(
            {.shape = LineEntity{.start = points[k], .end = points[(k + 1) % points.size()]}});
    }
    return loop;
}

RegionLoop circle(const Vec3& center, double radius, const Vec3& normal = Vec3::UnitZ())
{
    return {{.shape = CircleEntity{.center = center, .radius = radius, .normal = normal}}};
}

SweepShape extrusion(std::vector<RegionLoop> loops, const Vec3& vector,
                     const Vec3& normal = Vec3::UnitZ())
{
    SweepShape s;
    s.kind = SweepKind::Extrusion;
    s.section.normal = normal;
    s.section.loops = std::move(loops);
    s.vector = vector;
    return s;
}

// About +z, from the half plane y = 0, x > 0.
SweepShape revolution(std::vector<RegionLoop> loops, double angle)
{
    SweepShape s;
    s.kind = SweepKind::Revolution;
    s.section.normal = Vec3::UnitY();
    s.section.loops = std::move(loops);
    s.angle = angle;
    return s;
}

SweepShape box(const Vec3& corner, const Vec3& size)
{
    const Vec3 x(size.x(), 0, 0);
    const Vec3 y(0, size.y(), 0);
    return extrusion({polygon({corner, corner + x, corner + x + y, corner + y})},
                     Vec3(0, 0, size.z()));
}

// The half disc of radius r in the plane y = 0 as a full turn: a sphere. The
// arc goes from the pole -z to +z.
RegionLoop halfDisc(double r)
{
    // The frame of the normal -y has x along +x and y along +z.
    return {{.shape = ArcEntity{.center = Vec3::Zero(),
                                .radius = r,
                                .normal = -Vec3::UnitY(),
                                .startAngle = -kPi / 2,
                                .endAngle = kPi / 2}},
            {.shape = LineEntity{.start = Vec3(0, 0, r), .end = Vec3(0, 0, -r)}}};
}

SplineEntity wave()
{
    SplineEntity s;
    s.degree = 3;
    s.controlPoints = {Vec3(0, 0, 0), Vec3(1, 2, 0),  Vec3(2, -2, 0),
                       Vec3(3, 3, 0), Vec3(4, -1, 0), Vec3(5, 0, 0)};
    s.knots = {0, 0, 0, 0, 1, 2.5, 3, 3, 3, 3};
    s.weights = {1, 2, 1, 0.5, 1, 1};
    return s;
}

Vec3 randomPoint(std::mt19937& random, double range)
{
    std::uniform_real_distribution<double> u(-range, range);
    const double x = u(random);
    const double y = u(random);
    return {x, y, u(random)};
}

} // namespace

TEST_CASE("REQ-026-15: the places of a box, on its surface within the tolerance",
          "[mesher][sweep_volume]")
{
    const SweepVolume v(box(Vec3(1, 1, 1), Vec3(2, 3, 4)), kTol);
    CHECK(v.faces().size() == 6);
    CHECK(v.box().min.isApprox(Vec3::Constant(1 - kTol), 1e-14));
    CHECK(v.box().max.isApprox(Vec3(3 + kTol, 4 + kTol, 5 + kTol), 1e-14));
    CHECK(v.place(Vec3(2, 2, 2)) == PointPlace::Inside);
    CHECK(v.place(Vec3(0, 2, 2)) == PointPlace::Outside);
    for (const auto& [on, out] :
         {std::pair{Vec3(1, 2, 2), Vec3(-1, 0, 0)}, std::pair{Vec3(3, 2, 2), Vec3(1, 0, 0)},
          std::pair{Vec3(2, 1, 2), Vec3(0, -1, 0)}, std::pair{Vec3(2, 4, 2), Vec3(0, 1, 0)},
          std::pair{Vec3(2, 2, 1), Vec3(0, 0, -1)}, std::pair{Vec3(2, 2, 5), Vec3(0, 0, 1)}}) {
        CHECK(v.place(on) == PointPlace::On);
        CHECK(v.place(on + 0.9 * kTol * out) == PointPlace::On);
        CHECK(v.place(on - 0.9 * kTol * out) == PointPlace::On);
        CHECK(v.place(on + 1.1 * kTol * out) == PointPlace::Outside);
        CHECK(v.place(on - 1.1 * kTol * out) == PointPlace::Inside);
        CHECK_THAT(v.clearance(on + 0.5 * out), WithinAbs(0.5, 1e-14));
    }
    // The corners by the real distance, not axis by axis.
    const Vec3 diagonal = Vec3(1, 1, 1).normalized();
    CHECK(v.place(Vec3(3, 4, 5)) == PointPlace::On);
    CHECK(v.place(Vec3(3, 4, 5) + 0.9 * kTol * diagonal) == PointPlace::On);
    CHECK(v.place(Vec3(3, 4, 5) + 1.2 * kTol * diagonal) == PointPlace::Outside);
    CHECK(v.clearance(Vec3(2, 2, 2)) == 0.0);
}

TEST_CASE("REQ-026-15: a point level with the vertices is counted once", "[mesher][sweep_volume]")
{
    // A diamond with a notch: rays through its vertices, and along an edge.
    const SweepVolume v(extrusion({polygon({Vec3(-2, 0, 0), Vec3(0, -2, 0), Vec3(2, 0, 0),
                                            Vec3(3, 0, 0), Vec3(3, 2, 0), Vec3(0, 2, 0)})},
                                  Vec3(0, 0, 1)),
                        kTol);
    CHECK(v.place(Vec3(0, 0, 0.5)) == PointPlace::Inside);
    CHECK(v.place(Vec3(-3, 0, 0.5)) == PointPlace::Outside);
    CHECK(v.place(Vec3(2.5, 0, 0.5)) == PointPlace::On);
    CHECK(v.place(Vec3(4, 0, 0.5)) == PointPlace::Outside);
    CHECK(v.place(Vec3(-1, 2, 0.5)) == PointPlace::Outside);
    CHECK(v.place(Vec3(-1, -2, 0.5)) == PointPlace::Outside);
}

TEST_CASE("REQ-026-15: an oblique extrusion by the distance to its walls", "[mesher][sweep_volume]")
{
    const SweepVolume v(
        extrusion({polygon({Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(0, 1, 0)})},
                  Vec3(1, 0, 1)),
        kTol);
    const Vec3 on(0.5, 0.5, 0.5); // on the wall x = z
    const Vec3 out = Vec3(-1, 0, 1).normalized();
    CHECK(v.place(on) == PointPlace::On);
    CHECK(v.place(on + 0.95 * kTol * out) == PointPlace::On);
    CHECK(v.place(on + 1.05 * kTol * out) == PointPlace::Outside);
    CHECK(v.place(on - 1.05 * kTol * out) == PointPlace::Inside);
    CHECK(v.onFace(wall(3), on + 0.95 * kTol * out));
    CHECK_FALSE(v.onFace(wall(1), on));
    CHECK(v.place(Vec3(1.9, 0.5, 0.95)) == PointPlace::Inside);
    CHECK(v.place(Vec3(0.1, 0.5, 0.9)) == PointPlace::Outside);
    // Past the cap, beside the wall: the distance never overtakes the real one.
    CHECK(v.place(Vec3(2.0, 0.5, 1.0 + 2 * kTol)) == PointPlace::Outside);
    CHECK(v.clearance(Vec3(1.5, 0.5, 1.25)) <= 0.25 + 1e-14);
    CHECK(v.clearance(Vec3(1.5, 0.5, 1.25)) > 0.1);
    const SweepVolume::Pulled at = v.pullBack(Vec3(1.2, 0.3, 0.75));
    CHECK_THAT(at.fraction, WithinAbs(0.75, 1e-15));
    CHECK((at.point - Vec3(0.45, 0.3, 0)).norm() < 1e-15);
    CHECK_THAT(v.pullBack(Vec3(0, 0, -0.5)).fraction, WithinAbs(-0.5, 1e-15));
}

TEST_CASE("REQ-026-15: a tube, inside its wall and in its hole", "[mesher][sweep_volume]")
{
    const SweepVolume v(
        extrusion({circle(Vec3(5, 5, 0), 2), circle(Vec3(5, 5, 0), 1, -Vec3::UnitZ())},
                  Vec3(0, 0, 3)),
        kTol);
    CHECK(v.faces().size() == 4);
    std::mt19937 random(7);
    std::uniform_real_distribution<double> turn(-kPi, kPi);
    for (int k = 0; k < 500; ++k) {
        const double a = turn(random);
        const auto at = [&](double r) {
            return Vec3(5 + r * std::cos(a), 5 + r * std::sin(a), 1.3);
        };
        CHECK(v.place(at(0.5)) == PointPlace::Outside);
        CHECK(v.place(at(1.5)) == PointPlace::Inside);
        CHECK(v.place(at(2.5)) == PointPlace::Outside);
        for (const double r : {1.0, 2.0}) {
            CHECK(v.place(at(r)) == PointPlace::On);
            CHECK(v.place(at(r + 0.9 * kTol)) == PointPlace::On);
            CHECK(v.place(at(r - 0.9 * kTol)) == PointPlace::On);
        }
        CHECK(v.place(at(1 - 1.2 * kTol)) == PointPlace::Outside);
        CHECK(v.place(at(1 + 1.2 * kTol)) == PointPlace::Inside);
        CHECK(v.place(at(2 - 1.2 * kTol)) == PointPlace::Inside);
        CHECK(v.place(at(2 + 1.2 * kTol)) == PointPlace::Outside);
    }
}

TEST_CASE("REQ-026-15: an ellipse against its equation", "[mesher][sweep_volume]")
{
    const SweepVolume v(
        extrusion({{{.shape = EllipseEntity{.majorAxis = Vec3(3, 0, 0), .ratio = 1.0 / 3.0}}}},
                  Vec3(0, 0, 1)),
        kTol);
    std::mt19937 random(11);
    std::uniform_real_distribution<double> turn(-kPi, kPi);
    for (int k = 0; k < 2000; ++k) {
        Vec3 p = randomPoint(random, 3.2);
        p.z() = 0.4;
        const double f = (p.x() * p.x() / 9.0) + (p.y() * p.y());
        if (std::abs(f - 1.0) > 1e-6) {
            CHECK(v.place(p) == (f < 1.0 ? PointPlace::Inside : PointPlace::Outside));
        }
        // Just off the curve, along its normal.
        const double a = turn(random);
        const Vec3 on(3 * std::cos(a), std::sin(a), 0.4);
        const Vec3 out = Vec3(std::cos(a) / 3.0, std::sin(a), 0).normalized();
        CHECK(v.place(on) == PointPlace::On);
        CHECK(v.place(on + 1.5 * kTol * out) == PointPlace::Outside);
        CHECK(v.place(on - 1.5 * kTol * out) == PointPlace::Inside);
    }
}

TEST_CASE("REQ-026-15: a sphere as a full turn", "[mesher][sweep_volume]")
{
    const double r = 2.0;
    const SweepVolume v(revolution({halfDisc(r)}, 2 * kPi), kTol);
    CHECK(v.faces() == std::vector<FaceId>{wall(0)});
    CHECK(v.edgeOnAxis(0, 1));
    CHECK_FALSE(v.edgeOnAxis(0, 0));
    std::mt19937 random(13);
    for (int k = 0; k < 2000; ++k) {
        const Vec3 p = randomPoint(random, 2.2);
        const double d = p.norm();
        CHECK(v.place(p) == (d < r ? PointPlace::Inside : PointPlace::Outside));
        if (d > r) {
            CHECK(v.clearance(p) <= d - r + 1e-12);
            CHECK(v.clearance(p) >= 0.999 * (d - r));
        }
        const Vec3 u = p / d;
        CHECK(v.place(r * u) == PointPlace::On);
        CHECK(v.place((r + 0.9 * kTol) * u) == PointPlace::On);
        CHECK(v.place((r + 1.2 * kTol) * u) == PointPlace::Outside);
        CHECK(v.place((r - 1.2 * kTol) * u) == PointPlace::Inside);
    }
    // The axis is inside, its ends are the poles.
    CHECK(v.place(Vec3::Zero()) == PointPlace::Inside);
    CHECK(v.place(Vec3(0, 0, 1.5)) == PointPlace::Inside);
    CHECK(v.place(Vec3(1e-13, -1e-13, 1.5)) == PointPlace::Inside);
    CHECK(v.place(Vec3(0, 0, 2)) == PointPlace::On);
    CHECK(v.place(Vec3(0, 0, 2.1)) == PointPlace::Outside);
    CHECK(v.pullBack(Vec3(0, 0, 1.5)).fraction == 0.0);
}

TEST_CASE("REQ-026-15: a torus as a full turn", "[mesher][sweep_volume]")
{
    const SweepVolume v(revolution({circle(Vec3(3, 0, 0), 1, -Vec3::UnitY())}, 2 * kPi), kTol);
    std::mt19937 random(17);
    for (int k = 0; k < 2000; ++k) {
        const Vec3 p = randomPoint(random, 4.0);
        const double d = std::hypot(std::hypot(p.x(), p.y()) - 3.0, p.z());
        CHECK(v.place(p) == (d < 1.0 ? PointPlace::Inside : PointPlace::Outside));
    }
    CHECK(v.samples(wall(0)).borderCount == 0);
    CHECK(sameFace(v, wall(0), v, wall(0)));
}

TEST_CASE("REQ-026-15: partial turns, the caps and the axis", "[mesher][sweep_volume]")
{
    const RegionLoop square = polygon({Vec3(0, 0, 0), Vec3(0, 0, 1), Vec3(1, 0, 1), Vec3(1, 0, 0)});
    const auto polar = [](double r, double a, double z = 0.5) {
        return Vec3(r * std::cos(a), r * std::sin(a), z);
    };
    for (const double angle : {kPi / 3, kPi / 2, 1.5 * kPi}) {
        const SweepVolume v(revolution({square}, angle), kTol);
        CHECK(v.faces().size() == 5); // two caps, no wall on the axis
        CHECK(v.place(polar(0.5, 0.5 * angle)) == PointPlace::Inside);
        CHECK(v.place(polar(0.5, 0.0)) == PointPlace::On);
        CHECK(v.place(polar(0.5, angle)) == PointPlace::On);
        CHECK(v.place(polar(0.5, -0.1)) == PointPlace::Outside);
        CHECK(v.place(polar(0.5, angle + 0.1)) == PointPlace::Outside);
        CHECK(v.place(polar(1.0, 0.5 * angle)) == PointPlace::On);
        CHECK(v.place(polar(1.0, -0.1)) == PointPlace::Outside);
        CHECK(v.place(Vec3(0, 0, 0.5)) == PointPlace::On);
        CHECK(v.place(Vec3(0, 0, 1.5)) == PointPlace::Outside);
        // Off the caps by the distance, not by the angle.
        const Vec3 away(0, -1, 0);
        CHECK(v.place(polar(0.9, 0.0) + 0.9 * kTol * away) == PointPlace::On);
        CHECK(v.place(polar(0.9, 0.0) + 1.1 * kTol * away) == PointPlace::Outside);
        CHECK(v.place(polar(0.9, 0.0) - 1.1 * kTol * away) == PointPlace::Inside);
        CHECK(v.place(polar(1e-4, 0.0) + 1.1 * kTol * away) == PointPlace::Outside);
        // Opposite to the solid, near the axis: the distance to the axis.
        const double opposite = 0.5 * angle + kPi;
        CHECK(v.place(polar(0.9 * kTol, opposite)) == PointPlace::On);
        CHECK(v.place(polar(1.5 * kTol, opposite)) == PointPlace::Outside);

        CHECK_THAT(v.pullBack(polar(0.7, 0.25 * angle)).fraction, WithinAbs(0.25, 1e-14));
        CHECK((v.pullBack(polar(0.7, 0.25 * angle)).point - Vec3(0.7, 0, 0.5)).norm() < 1e-14);
        CHECK_THAT(v.pullBack(polar(0.7, -0.1)).fraction, WithinAbs(-0.1 / angle, 1e-14));
        CHECK_THAT(v.pullBack(polar(0.7, angle + 0.1)).fraction,
                   WithinAbs(1.0 + 0.1 / angle, 1e-14));
        CHECK(v.pullBack(Vec3(0, 0, 0.3)).fraction == 0.0);
    }
}

TEST_CASE("REQ-026-13: the edges by the length of their arc", "[mesher][sweep_volume]")
{
    // The ellipse of half axes 3 and 1 from t = 0.3 to 2.9, and a NURBS.
    const EllipseEntity ellipse{
        .majorAxis = Vec3(3, 0, 0), .ratio = 1.0 / 3.0, .startParameter = 0.3, .endParameter = 2.9};
    const auto ellipsePoint = [](double t) { return Vec3(3 * std::cos(t), std::sin(t), 0); };
    for (const EdgeShape& shape : std::array<EdgeShape, 2>{ellipse, wave()}) {
        const RegionEdge forward{.shape = shape, .reversed = false};
        const RegionEdge backward{.shape = shape, .reversed = true};
        const SweepVolume a(extrusion({{forward}}, Vec3(0, 0, 1)), kTol);
        const SweepVolume b(extrusion({{backward}}, Vec3(0, 0, 1)), kTol);
        const double length = a.edgeLength(0, 0);
        CHECK_THAT(b.edgeLength(0, 0), WithinAbs(length, 1e-14 * length));
        // The length of the way in small chords: an error of h^2 / 24 times
        // the curvature squared, taken out by Richardson.
        const auto chords = [&](int n, double to) {
            double sum = 0.0;
            Vec3 before = a.edgePoint(0, 0, 0.0);
            for (int k = 1; k <= n; ++k) {
                const Vec3 p = a.edgePoint(0, 0, to * k / n);
                sum += (p - before).norm();
                before = p;
            }
            return sum;
        };
        for (const double s : {0.1, 0.37, 0.5, 0.93, 1.0}) {
            const double rough = chords(2000, s);
            const double fine = chords(4000, s);
            CHECK_THAT((4.0 * fine - rough) / 3.0, WithinAbs(s * length, 1e-8 * length));
        }
        // The same points from both sides, and the ends exact.
        for (int k = 0; k <= 1000; ++k) {
            const double s = k / 1000.0;
            const Vec3 p = a.edgePoint(0, 0, s);
            CHECK((p - b.edgePoint(0, 0, 1.0 - s)).norm() < 1e-13 * length);
            const SweepVolume::OnEdge at = a.nearestOnEdge(0, 0, p);
            CHECK(at.distance < 1e-13);
            CHECK_THAT(at.fraction, WithinAbs(s, 1e-12));
            CHECK_THAT(b.nearestOnEdge(0, 0, p).fraction, WithinAbs(1.0 - s, 1e-12));
        }
    }
    const SweepVolume v(extrusion({{{.shape = ellipse}}}, Vec3(0, 0, 1)), kTol);
    CHECK((v.edgePoint(0, 0, 0.0) - ellipsePoint(0.3)).norm() < 1e-15);
    CHECK((v.edgePoint(0, 0, 1.0) - ellipsePoint(2.9)).norm() < 1e-15);
    // By symmetry, the middle of the arc from t to pi - t is the end of the
    // minor axis.
    EllipseEntity symmetric = ellipse;
    symmetric.endParameter = kPi - 0.3;
    const SweepVolume w(extrusion({{{.shape = symmetric}}}, Vec3(0, 0, 1)), kTol);
    CHECK((w.edgePoint(0, 0, 0.5) - Vec3(0, 1, 0)).norm() < 1e-14);
}

TEST_CASE("REQ-026-13: lines, arcs and circles by their fraction", "[mesher][sweep_volume]")
{
    const SweepVolume v(
        extrusion({{{.shape = LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(0, 0, 0)},
                     .reversed = true}},
                   circle(Vec3(0, 0, 0), 2)},
                  Vec3(0, 0, 1)),
        kTol);
    CHECK(v.edgeLength(0, 0) == 4.0);
    CHECK((v.edgePoint(0, 0, 0.25) - Vec3(1, 0, 0)).norm() < 1e-15);
    CHECK_THAT(v.nearestOnEdge(0, 0, Vec3(3, 1, 0)).fraction, WithinAbs(0.75, 1e-15));
    CHECK_THAT(v.nearestOnEdge(0, 0, Vec3(3, 1, 0)).distance, WithinAbs(1.0, 1e-15));
    CHECK(v.nearestOnEdge(0, 0, Vec3(9, 0, 0)).fraction == 1.0);
    CHECK_THAT(v.edgeLength(1, 0), WithinAbs(4 * kPi, 1e-14));
    CHECK((v.edgePoint(1, 0, 0.25) - Vec3(0, 2, 0)).norm() < 1e-15);
    CHECK_THAT(v.nearestOnEdge(1, 0, Vec3(0, -3, 0)).fraction, WithinAbs(0.75, 1e-15));
    // The seam is the start, from either side.
    CHECK(v.nearestOnEdge(1, 0, Vec3(2, -1e-12, 0)).fraction == 0.0);
    CHECK(v.nearestOnEdge(1, 0, Vec3(2, 1e-12, 0)).fraction < 1e-11);
}

TEST_CASE("REQ-026-13: the same face of two boxes, and not a part of it", "[mesher][sweep_volume]")
{
    const SweepVolume a(box(Vec3(0, 0, 0), Vec3(1, 1, 1)), kTol);
    const SweepVolume right(box(Vec3(1, 0, 0), Vec3(1, 1, 1)), kTol);
    const SweepVolume above(box(Vec3(0, 0, 1), Vec3(1, 1, 2)), kTol);
    const SweepVolume larger(box(Vec3(1, 0, 0), Vec3(1, 2, 1)), kTol);
    CHECK(sameFace(a, wall(1), right, wall(3)));
    CHECK(sameFace(right, wall(3), a, wall(1)));
    CHECK_FALSE(sameFace(a, wall(1), right, wall(1)));
    CHECK_FALSE(sameFace(a, wall(1), right, kStart));
    CHECK(sameFace(a, kEnd, above, kStart));
    CHECK_FALSE(sameFace(a, kStart, above, kStart));
    CHECK_FALSE(sameFace(a, wall(1), larger, wall(3)));
    CHECK_FALSE(sameFace(larger, wall(3), a, wall(1)));
    // A cap on a wall: a box lying on its side.
    const SweepVolume side(
        extrusion({polygon({Vec3(1, 0, 0), Vec3(1, 1, 0), Vec3(1, 1, 1), Vec3(1, 0, 1)})},
                  Vec3(3, 0, 0), Vec3::UnitX()),
        kTol);
    CHECK(sameFace(a, wall(1), side, kStart));
    CHECK(sameFace(side, kStart, a, wall(1)));
}

TEST_CASE("REQ-026-13: one border, two faces", "[mesher][sweep_volume]")
{
    // A disc, by an extrusion and by the turn of a radius; the half sphere on
    // it; an annulus with the same outer circle.
    const SweepVolume cylinder(extrusion({circle(Vec3::Zero(), 1)}, Vec3(0, 0, -1), -Vec3::UnitZ()),
                               kTol);
    const SweepVolume turned(
        revolution({polygon({Vec3(0, 0, 0), Vec3(0, 0, 2), Vec3(1, 0, 2), Vec3(1, 0, 0)})},
                   2 * kPi),
        kTol);
    const RegionLoop quarter{{.shape = LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(1, 0, 0)}},
                             {.shape = ArcEntity{.center = Vec3::Zero(),
                                                 .radius = 1.0,
                                                 .normal = -Vec3::UnitY(),
                                                 .startAngle = 0.0,
                                                 .endAngle = kPi / 2}},
                             {.shape = LineEntity{.start = Vec3(0, 0, 1), .end = Vec3(0, 0, 0)}}};
    const SweepVolume dome(revolution({quarter}, 2 * kPi), kTol);
    CHECK(sameFace(cylinder, kStart, turned, wall(3)));
    CHECK(sameFace(turned, wall(3), cylinder, kStart));
    CHECK(sameFace(cylinder, kStart, dome, wall(0)));
    CHECK_FALSE(sameFace(cylinder, kStart, dome, wall(1)));
    CHECK_FALSE(sameFace(dome, wall(1), cylinder, kStart));
    for (const double hole : {0.5, 0.01}) {
        const SweepVolume tube(
            extrusion({circle(Vec3::Zero(), 1), circle(Vec3(0.3, 0.1, 0), hole, -Vec3::UnitZ())},
                      Vec3(0, 0, 1)),
            kTol);
        CHECK_FALSE(sameFace(cylinder, kStart, tube, kStart));
        CHECK_FALSE(sameFace(tube, kStart, cylinder, kStart));
        // The pin in its hole.
        const SweepVolume pin(extrusion({circle(Vec3(0.3, 0.1, 0), hole)}, Vec3(0, 0, 1)), kTol);
        CHECK(sameFace(tube, wall(0, 1), pin, wall(0)));
        CHECK_FALSE(sameFace(tube, wall(0, 0), pin, wall(0)));
    }
    // The walls of a cylinder by both ways.
    const SweepVolume up(extrusion({circle(Vec3::Zero(), 1)}, Vec3(0, 0, 2)), kTol);
    CHECK(sameFace(up, wall(0), turned, wall(2)));
    CHECK(sameFace(up, kEnd, turned, wall(1)));
}

TEST_CASE("REQ-026-13: the sectors of a cylinder cut in four", "[mesher][sweep_volume]")
{
    const auto sector = [](double from) {
        const double to = from + kPi / 2;
        const Vec3 a(std::cos(from), std::sin(from), 0);
        const Vec3 b(std::cos(to), std::sin(to), 0);
        return extrusion({{{.shape = LineEntity{.start = Vec3::Zero(), .end = a}},
                           {.shape = ArcEntity{.radius = 1.0, .startAngle = from, .endAngle = to}},
                           {.shape = LineEntity{.start = b, .end = Vec3::Zero()}}}},
                         Vec3(0, 0, 1));
    };
    const SweepVolume first(sector(0.0), kTol);
    const SweepVolume second(sector(kPi / 2), kTol);
    CHECK(sameFace(first, wall(2), second, wall(0)));
    CHECK_FALSE(sameFace(first, wall(0), second, wall(2)));
    CHECK_FALSE(sameFace(first, wall(1), second, wall(1)));
    // The same sector turned from its start: its caps are walls of the others.
    const SweepVolume turned(
        revolution({polygon({Vec3(0, 0, 0), Vec3(0, 0, 1), Vec3(1, 0, 1), Vec3(1, 0, 0)})},
                   kPi / 2),
        kTol);
    CHECK(sameFace(turned, kStart, first, wall(0)));
    CHECK(sameFace(turned, kEnd, first, wall(2)));
    CHECK(sameFace(turned, wall(3), first, kStart));
    CHECK(sameFace(turned, wall(1), first, kEnd));
    CHECK(sameFace(turned, wall(2), first, wall(1)));
}

TEST_CASE("REQ-026-13: the samples of a face lie on it", "[mesher][sweep_volume]")
{
    const std::vector<SweepShape> shapes{
        box(Vec3(0, 0, 0), Vec3(1, 2, 3)),
        extrusion({circle(Vec3::Zero(), 2), circle(Vec3(0.5, 0, 0), 1, -Vec3::UnitZ())},
                  Vec3(0.5, 0.2, 1)),
        revolution({halfDisc(1.0)}, 2 * kPi), revolution({halfDisc(1.0)}, 2.0),
        revolution({circle(Vec3(3, 0, 0), 1, -Vec3::UnitY())}, 4.0)};
    for (const SweepShape& shape : shapes) {
        const SweepVolume v(shape, kTol);
        for (const FaceId& face : v.faces()) {
            const SweepVolume::Samples samples = v.samples(face);
            CHECK(samples.points.size() > samples.borderCount);
            const fem::geom::Box b = v.faceBox(face);
            for (std::size_t k = 0; k < samples.points.size(); ++k) {
                const Vec3& p = samples.points[k];
                CHECK(v.onFace(face, p));
                CHECK(v.onBorder(face, p) == (k < samples.borderCount));
                CHECK(v.place(p) == PointPlace::On);
                CHECK((p.array() >= b.min.array()).all());
                CHECK((p.array() <= b.max.array()).all());
            }
            CHECK(sameFace(v, face, v, face));
        }
    }
}
