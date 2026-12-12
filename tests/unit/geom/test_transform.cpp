#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/curve_algorithms.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

// Feature 017, T03 (design §5.1; REQ-017-05, 09, NFR-017-01): the rotation,
// scaling and mirror of each shape keep the kind, and the curve of the
// image is the image of the curve, also far from the origin.

namespace {

// The value of an optional a test has just required: clang-tidy's
// bugprone-unchecked-optional-access does not see through Catch2's REQUIRE.
template <typename T>
const T& checked(const std::optional<T>& value)
{
    if (!value.has_value()) {
        throw std::logic_error("the optional is empty");
    }
    return *value;
}

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Color;
using fem::geom::EllipseEntity;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LayerId;
using fem::geom::LineEntity;
using fem::geom::PointEntity;
using fem::geom::PolylineEntity;
using fem::geom::Similarity;
using fem::geom::SplineEntity;
using fem::geom::Vec3;

constexpr double kPi = std::numbers::pi;
constexpr int kSamples = 200;

// The shapes, in the XY plane and tilted, around `at`.
std::vector<std::pair<std::string, EntityShape>> shapesAround(const Vec3& at)
{
    const Vec3 tilted = Vec3(1.0, -2.0, 3.0).normalized();
    std::vector<std::pair<std::string, EntityShape>> shapes = {
        {"line", LineEntity{.start = at + Vec3(1, 2, 0.5), .end = at + Vec3(4, -1, 2)}},
        {"polyline with arcs", PolylineEntity{.vertices = {at + Vec3(0, 0, 1), at + Vec3(3, 0, 1),
                                                           at + Vec3(3, 2, 1), at + Vec3(0, 3, 1)},
                                              .closed = true,
                                              .bulges = {0.0, 0.6, -0.4, 0.0},
                                              .normal = Vec3::UnitZ()}},
        {"straight 3D polyline",
         PolylineEntity{.vertices = {at, at + Vec3(1, 1, 1), at + Vec3(2, 0, 3)}}},
        {"circle", CircleEntity{.center = at + Vec3(2, 1, 0), .radius = 1.5, .normal = tilted}},
        {"arc", ArcEntity{.center = at + Vec3(-1, 2, 0),
                          .radius = 2.0,
                          .normal = Vec3::UnitZ(),
                          .startAngle = 0.3,
                          .endAngle = 2.0}},
        {"arc across the seam", ArcEntity{.center = at,
                                          .radius = 1.0,
                                          .normal = Vec3::UnitZ(),
                                          .startAngle = 5.5,
                                          .endAngle = 1.0}},
        {"tilted arc", ArcEntity{.center = at + Vec3(1, 1, 1),
                                 .radius = 0.8,
                                 .normal = tilted,
                                 .startAngle = 1.0,
                                 .endAngle = 4.0}},
        {"downward arc", ArcEntity{.center = at,
                                   .radius = 1.2,
                                   .normal = -Vec3::UnitZ(),
                                   .startAngle = 0.5,
                                   .endAngle = 2.5}},
        {"ellipse", EllipseEntity{.center = at + Vec3(3, 3, 0),
                                  .majorAxis = Vec3(2, 1, 0),
                                  .ratio = 0.4,
                                  .normal = Vec3::UnitZ()}},
        {"elliptical arc", EllipseEntity{.center = at,
                                         .majorAxis = Vec3(1, -2, 0),
                                         .ratio = 0.6,
                                         .normal = Vec3::UnitZ(),
                                         .startParameter = 0.4,
                                         .endParameter = 3.9}},
        {"tilted elliptical arc", EllipseEntity{.center = at,
                                                .majorAxis = 2.0 * tilted.unitOrthogonal(),
                                                .ratio = 0.5,
                                                .normal = tilted,
                                                .startParameter = -1.0,
                                                .endParameter = 2.0}},
        {"weighted spline", SplineEntity{.degree = 2,
                                         .controlPoints = {at, at + Vec3(1, 2, 0),
                                                           at + Vec3(3, 2, 1), at + Vec3(4, 0, 0)},
                                         .knots = {0, 0, 0, 0.5, 1, 1, 1},
                                         .weights = {1.0, 2.0, 0.5, 1.0}}},
    };
    const std::vector<Vec3> fit = {at, at + Vec3(2, 1, 0), at + Vec3(1, 3, 1), at + Vec3(-1, 1, 0)};
    const auto closed = fem::geom::splineThroughPoints(fit, true, 1e-9);
    REQUIRE(closed.has_value());
    shapes.emplace_back("closed spline", closed.value_or(SplineEntity{}));
    return shapes;
}

// The point x whose image under `s` is y.
Vec3 preimage(const Similarity& s, const Vec3& y)
{
    return s.q.transpose() * ((y - s.base - s.shift) / s.scale) + s.base;
}

// Every sample of `from`, carried by `carry`, lies on `onto`.
double farthest(const fem::geom::Curve& from, const fem::geom::Curve& onto, double tol,
                const auto& carry)
{
    const auto domain = from.domain();
    double worst = 0.0;
    for (int k = 0; k <= kSamples; ++k) {
        const double t = domain.t0 + (domain.t1 - domain.t0) * k / kSamples;
        const Vec3 p = carry(from.point(t));
        worst = std::max(worst, fem::geom::closestPoint(onto, p, tol).distance);
    }
    return worst;
}

} // namespace

TEST_CASE("each shape turned, scaled and mirrored is the image of the original",
          "[geom][transform]")
{
    const double far = GENERATE(0.0, 1e6);
    const Vec3 at(far, far, 0.0);
    const Vec3 base = at + Vec3(0.5, -0.25, 0.75);
    const auto mirror = Similarity::mirror(base, base + Vec3(2.0, 1.0, 5.0), 1e-9);
    REQUIRE(mirror.has_value());
    Similarity moved = Similarity::rotationZ(base, -2.2);
    moved.shift = Vec3(3.0, -4.0, 1.0);
    const std::vector<std::pair<std::string, Similarity>> similarities = {
        {"rotation", Similarity::rotationZ(base, 0.7)},
        {"scaling", Similarity::scaling(base, 2.5)},
        {"shrinking", Similarity::scaling(base, 0.1)},
        {"mirror", mirror.value_or(Similarity{})},
        {"rotation and shift", moved},
    };
    // The tolerance follows the size of the coordinates (NFR-017-01).
    const double tol = 1e-10 * (1.0 + at.norm());

    for (const auto& [shapeName, shape] : shapesAround(at)) {
        for (const auto& [name, s] : similarities) {
            INFO(shapeName << " by " << name << " at " << far);
            const Entity original{.id = EntityId{3},
                                  .shape = shape,
                                  .layer = LayerId{2},
                                  .color = Color{.r = 1, .g = 2, .b = 3}};
            const Entity image = fem::geom::transformed(original, s, EntityId{8});
            CHECK(image.id == EntityId{8});
            CHECK(image.layer == original.layer);
            CHECK(image.color == original.color);
            REQUIRE(image.shape.index() == original.shape.index());

            const auto before = fem::geom::curveOf(original);
            const auto after = fem::geom::curveOf(image);
            REQUIRE(before != nullptr);
            REQUIRE(after != nullptr);
            CHECK(farthest(*before, *after, tol, [&](const Vec3& p) { return s.apply(p); }) <=
                  tol * 10.0 * s.scale);
            CHECK(farthest(*after, *before, tol, [&](const Vec3& p) { return preimage(s, p); }) <=
                  tol * 10.0);
            // The same stretch: the length scales with s.
            const double ratio = fem::geom::length(*after) / fem::geom::length(*before);
            CHECK(std::abs(ratio - s.scale) <= 1e-9 * s.scale);
        }
    }
}

TEST_CASE("a point is carried by the similarity", "[geom][transform]")
{
    const Similarity s = Similarity::rotationZ(Vec3(1, 1, 0), kPi / 2.0);
    const Entity point{.id = EntityId{1}, .shape = PointEntity{.position = Vec3(2, 1, 5)}};
    const auto moved =
        std::get<PointEntity>(fem::geom::transformed(point, s, EntityId{1}).shape).position;
    CHECK((moved - Vec3(1, 2, 5)).norm() <= 1e-15);
}

TEST_CASE("the mirror of a vertical or empty line is refused", "[geom][transform]")
{
    CHECK_FALSE(Similarity::mirror(Vec3(1, 2, 0), Vec3(1, 2, 7), 1e-9).has_value());
    CHECK_FALSE(Similarity::mirror(Vec3(1, 2, 0), Vec3(1, 2, 0), 1e-9).has_value());
    const auto mirror = Similarity::mirror(Vec3(0, 0, 0), Vec3(1, 1, 3), 1e-9);
    REQUIRE(mirror.has_value());
    const Similarity s = mirror.value_or(Similarity{});
    CHECK(s.reflects());
    // The line is fixed and the plane stays horizontal.
    CHECK((s.apply(Vec3(2, 2, 4)) - Vec3(2, 2, 4)).norm() <= 1e-15);
    CHECK((s.apply(Vec3(1, 0, 2)) - Vec3(0, 1, 2)).norm() <= 1e-15);
    CHECK_FALSE(Similarity::rotationZ(Vec3::Zero(), 1.0).reflects());
}

TEST_CASE("a mirror swaps the ends of an arc and negates the bulges", "[geom][transform]")
{
    const auto s = Similarity::mirror(Vec3::Zero(), Vec3::UnitX(), 1e-9);
    REQUIRE(s.has_value());
    const Entity arc{.id = EntityId{1},
                     .shape = ArcEntity{.center = Vec3::Zero(),
                                        .radius = 1.0,
                                        .normal = Vec3::UnitZ(),
                                        .startAngle = 0.25,
                                        .endAngle = 1.0}};
    const auto image =
        std::get<ArcEntity>(fem::geom::transformed(arc, checked(s), EntityId{1}).shape);
    CHECK(std::abs(image.startAngle - (2.0 * kPi - 1.0)) <= 1e-12);
    CHECK(std::abs(image.endAngle - (2.0 * kPi - 0.25)) <= 1e-12);

    const Entity polyline{
        .id = EntityId{2},
        .shape = PolylineEntity{.vertices = {Vec3::Zero(), Vec3::UnitX()}, .bulges = {0.5}}};
    const auto bulges =
        std::get<PolylineEntity>(fem::geom::transformed(polyline, checked(s), EntityId{2}).shape)
            .bulges;
    CHECK(bulges == std::vector<double>{-0.5});

    const Entity ellipse{.id = EntityId{3},
                         .shape = EllipseEntity{.center = Vec3::Zero(),
                                                .majorAxis = Vec3::UnitX(),
                                                .ratio = 0.5,
                                                .normal = Vec3::UnitZ()}};
    const auto full =
        std::get<EllipseEntity>(fem::geom::transformed(ellipse, checked(s), EntityId{3}).shape);
    CHECK(full.startParameter == 0.0);
    CHECK(std::abs(full.endParameter - 2.0 * kPi) <= 1e-15);
}
