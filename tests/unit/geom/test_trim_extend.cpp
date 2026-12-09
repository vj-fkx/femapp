#include <fem/geom/command_input.hpp>
#include <fem/geom/construction.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/modify.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// Feature 017 (design §5.4; REQ-017-14 to 18): the parameter of a click,
// the cuts, TRIM, EXTEND and the fence.

namespace {

using fem::geom::ArcEntity;
using fem::geom::CircleEntity;
using fem::geom::Curve;
using fem::geom::EllipseEntity;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::EntityShape;
using fem::geom::LineEntity;
using fem::geom::PolylineEntity;
using fem::geom::Ray;
using fem::geom::SplineEntity;
using fem::geom::Vec3;

constexpr int kDense = 100000;

double distanceToRay(const Ray& ray, const Vec3& x)
{
    const Vec3 d = ray.direction.normalized();
    const Vec3 r = x - ray.origin;
    return (r - r.dot(d) * d).norm();
}

// The least distance from the line of the ray to the curve, by a dense
// search.
double denseLeast(const Curve& curve, const Ray& ray)
{
    const auto domain = curve.domain();
    double least = std::numeric_limits<double>::infinity();
    for (int k = 0; k <= kDense; ++k) {
        const double t = domain.t0 + (domain.t1 - domain.t0) * k / kDense;
        least = std::min(least, distanceToRay(ray, curve.point(t)));
    }
    return least;
}

std::vector<std::pair<std::string, EntityShape>> shapesAround(const Vec3& at)
{
    const Vec3 tilted = Vec3(1.0, -2.0, 3.0).normalized();
    std::vector<std::pair<std::string, EntityShape>> shapes = {
        {"line", LineEntity{.start = at + Vec3(-2, -1, 0), .end = at + Vec3(3, 2, 1)}},
        {"polyline", PolylineEntity{.vertices = {at + Vec3(-2, 0, 0), at + Vec3(0, 0, 0),
                                                 at + Vec3(1, 2, 0), at + Vec3(3, 2, 0)},
                                    .closed = true,
                                    .bulges = {0.0, 0.8, -0.5, 0.3},
                                    .normal = Vec3::UnitZ()}},
        {"tilted circle", CircleEntity{.center = at, .radius = 2.0, .normal = tilted}},
        {"arc", ArcEntity{.center = at + Vec3(0, 1, 0),
                          .radius = 1.5,
                          .normal = Vec3::UnitZ(),
                          .startAngle = 4.0,
                          .endAngle = 2.0}},
        {"ellipse", EllipseEntity{.center = at,
                                  .majorAxis = Vec3(3, 1, 0),
                                  .ratio = 0.3,
                                  .normal = Vec3::UnitZ(),
                                  .startParameter = 0.5,
                                  .endParameter = 5.0}},
    };
    const std::vector<Vec3> fit = {at + Vec3(-3, 0, 0), at + Vec3(-1, 2, 1), at + Vec3(1, -1, 0),
                                   at + Vec3(3, 1, -1)};
    const auto spline = fem::geom::splineThroughPoints(fit, false, 1e-9);
    REQUIRE(spline.has_value());
    shapes.emplace_back("spline", spline.value_or(SplineEntity{}));
    return shapes;
}

} // namespace

TEST_CASE("the parameter of a click is the point nearest the ray", "[geom][trim_extend]")
{
    const double far = GENERATE(0.0, 1e6);
    const Vec3 at(far, -far, 0.0);
    const double tol = 1e-9 * (1.0 + far);
    // Targets around the shapes, some on them and some beside them.
    const std::vector<Vec3> targets = {at + Vec3(0.3, 0.2, 0), at + Vec3(2.5, 1.8, 0.4),
                                       at + Vec3(-1.5, 0.5, 0), at + Vec3(1.0, -1.2, 0.8),
                                       at + Vec3(-2.6, 1.9, -0.3)};
    for (const auto& [name, shape] : shapesAround(at)) {
        const auto curve = fem::geom::curveOf(Entity{.id = EntityId{1}, .shape = shape});
        REQUIRE(curve != nullptr);
        for (const Vec3& target : targets) {
            // The view from the top, an oblique orthographic view and a
            // perspective one from an eye.
            const Vec3 eye = at + Vec3(8, -15, 20);
            const std::vector<std::pair<std::string, Ray>> rays = {
                {"top", Ray{.origin = target + Vec3(0, 0, 50), .direction = -Vec3::UnitZ()}},
                {"oblique", Ray{.origin = target + Vec3(-10, -10, 20),
                                .direction = Vec3(1, 1, -2).normalized()}},
                {"perspective", Ray{.origin = eye, .direction = (target - eye).normalized()}},
            };
            for (const auto& [view, ray] : rays) {
                INFO(name << ", " << view << " view, at " << far);
                const double t = fem::geom::pickParameter(*curve, ray, tol);
                const auto domain = curve->domain();
                CHECK(domain.t0 <= t);
                CHECK(t <= domain.t1);
                const double found = distanceToRay(ray, curve->point(t));
                CHECK(found <= denseLeast(*curve, ray) + 1e-9 * (1.0 + far));
            }
        }
    }
}

TEST_CASE("a click on the axis of a circle picks its start", "[geom][trim_extend]")
{
    const auto curve = fem::geom::curveOf(Entity{
        .id = EntityId{1},
        .shape = CircleEntity{.center = Vec3::Zero(), .radius = 1.0, .normal = Vec3::UnitZ()}});
    const Ray axis{.origin = Vec3(0, 0, 10), .direction = -Vec3::UnitZ()};
    CHECK(fem::geom::pickParameter(*curve, axis, 1e-9) == curve->domain().t0);
}
