#include <fem/geom/plane_frame.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <Eigen/Geometry>
#include <cmath>
#include <random>

// Feature 016, T03 (design §5.1, REQ-016-01, 02): the axes of a plane by the
// arbitrary axis algorithm of DXF.

namespace {

using fem::geom::planeFrame;
using fem::geom::PlaneFrame;
using fem::geom::Vec3;

// Exact where the algorithm only swaps and negates unit vectors; 1e-15 for
// the normalized cross products.
constexpr double kTolerance = 1e-15;

bool near(const Vec3& a, const Vec3& b, double tolerance = kTolerance)
{
    return (a - b).norm() <= tolerance;
}

// Orthonormal, right-handed, z along `normal`.
void checkFrame(const PlaneFrame& frame, const Vec3& normal)
{
    CHECK(near(frame.z, normal.normalized()));
    CHECK(std::abs(frame.x.norm() - 1.0) <= 1e-15);
    CHECK(std::abs(frame.y.norm() - 1.0) <= 1e-15);
    CHECK(std::abs(frame.x.dot(frame.z)) <= 1e-15);
    CHECK(std::abs(frame.y.dot(frame.z)) <= 1e-15);
    CHECK(std::abs(frame.x.dot(frame.y)) <= 1e-15);
    CHECK(near(frame.x.cross(frame.y), frame.z, 1e-15));
}

} // namespace

TEST_CASE("the axes of the plane of +Z are the world axes", "[geom][plane_frame]")
{
    const PlaneFrame frame = planeFrame(Vec3::UnitZ());
    CHECK(frame.x == Vec3::UnitX());
    CHECK(frame.y == Vec3::UnitY());
    CHECK(frame.z == Vec3::UnitZ());
    // The length of the normal does not matter.
    const PlaneFrame scaled = planeFrame(Vec3(0.0, 0.0, 5.0));
    CHECK(scaled.x == Vec3::UnitX());
    CHECK(scaled.y == Vec3::UnitY());
}

TEST_CASE("the axes of the planes of the world axes, as in DXF", "[geom][plane_frame]")
{
    struct Case
    {
        Vec3 normal;
        Vec3 x;
        Vec3 y;
    };
    // The values of the DXF reference: Wy x N near the z axis, Wz x N else.
    const auto [normal, x, y] = GENERATE(Case{-Vec3::UnitZ(), -Vec3::UnitX(), Vec3::UnitY()},
                                         Case{Vec3::UnitX(), Vec3::UnitY(), Vec3::UnitZ()},
                                         Case{-Vec3::UnitX(), -Vec3::UnitY(), Vec3::UnitZ()},
                                         Case{Vec3::UnitY(), -Vec3::UnitX(), Vec3::UnitZ()},
                                         Case{-Vec3::UnitY(), Vec3::UnitX(), Vec3::UnitZ()});
    const PlaneFrame frame = planeFrame(normal);
    CHECK(near(frame.x, x));
    CHECK(near(frame.y, y));
    checkFrame(frame, normal);
}

TEST_CASE("the threshold of 1/64 picks the reference axis", "[geom][plane_frame]")
{
    // Just inside the threshold: x comes from Wy, so it stays in the XZ plane.
    const Vec3 inside(0.015, 0.0, 1.0);
    const PlaneFrame near1 = planeFrame(inside);
    CHECK(std::abs(near1.x.y()) <= kTolerance);
    CHECK(near1.x.x() > 0.99);
    checkFrame(near1, inside);

    // Just outside: x comes from Wz, so it is horizontal (z = 0).
    const Vec3 outside(0.02, 0.0, 1.0);
    const PlaneFrame far1 = planeFrame(outside);
    CHECK(std::abs(far1.x.z()) <= kTolerance);
    CHECK(far1.x.y() > 0.99);
    checkFrame(far1, outside);
}

TEST_CASE("the axes of any plane are orthonormal and right-handed", "[geom][plane_frame]")
{
    std::mt19937 random(7);
    std::uniform_real_distribution<double> component(-1.0, 1.0);
    for (int i = 0; i < 1000; ++i) {
        Vec3 normal(component(random), component(random), component(random));
        if (normal.norm() < 1e-3) {
            continue;
        }
        normal *= 1e3 * component(random) + 1.5e3; // any length
        checkFrame(planeFrame(normal), normal);
    }
}
