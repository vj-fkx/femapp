// REQ-024-01, 05: the plane tensor: principal stresses, von Mises, Tresca and
// the constitutive matrices, against values by hand.

#include <fem/core/plane.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>
#include <numbers>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using fem::core::PlaneState;
using fem::core::PlaneTensor;

TEST_CASE("uniaxial stress", "[plane][tensor]")
{
    const PlaneTensor s{.xx = 100.0, .yy = 0.0, .xy = 0.0, .zz = 0.0};
    const auto p = fem::core::principal(s);
    CHECK_THAT(p.s1, WithinAbs(100.0, 1e-12));
    CHECK_THAT(p.s2, WithinAbs(0.0, 1e-12));
    CHECK_THAT(p.s3, WithinAbs(0.0, 1e-12));
    CHECK_THAT(p.angle, WithinAbs(0.0, 1e-12));
    CHECK_THAT(fem::core::vonMises(s), WithinRel(100.0, 1e-12));
    CHECK_THAT(fem::core::tresca(s), WithinRel(100.0, 1e-12));

    // Compression along y: the larger principal stress (0) lies along x.
    const PlaneTensor c{.xx = 0.0, .yy = -50.0, .xy = 0.0, .zz = 0.0};
    const auto pc = fem::core::principal(c);
    CHECK_THAT(pc.s1, WithinAbs(0.0, 1e-12));
    CHECK_THAT(pc.s3, WithinAbs(-50.0, 1e-12));
    CHECK_THAT(pc.angle, WithinAbs(0.0, 1e-12));
}

TEST_CASE("pure shear", "[plane][tensor]")
{
    const PlaneTensor s{.xx = 0.0, .yy = 0.0, .xy = 40.0, .zz = 0.0};
    const auto p = fem::core::principal(s);
    CHECK_THAT(p.s1, WithinRel(40.0, 1e-12));
    CHECK_THAT(p.s2, WithinAbs(0.0, 1e-12));
    CHECK_THAT(p.s3, WithinRel(-40.0, 1e-12));
    CHECK_THAT(p.angle, WithinRel(std::numbers::pi / 4.0, 1e-12));
    CHECK_THAT(fem::core::vonMises(s), WithinRel(40.0 * std::sqrt(3.0), 1e-12));
    CHECK_THAT(fem::core::tresca(s), WithinRel(80.0, 1e-12));

    const PlaneTensor n{.xx = 0.0, .yy = 0.0, .xy = -40.0, .zz = 0.0};
    CHECK_THAT(fem::core::principal(n).angle, WithinRel(-std::numbers::pi / 4.0, 1e-12));
}

TEST_CASE("principal angle and the out-of-plane stress", "[plane][tensor]")
{
    // sx = 30, sy = -10, txy = 20: centre 10, radius sqrt(400 + 400).
    const PlaneTensor s{.xx = 30.0, .yy = -10.0, .xy = 20.0, .zz = 5.0};
    const auto p = fem::core::principal(s);
    const double r = std::sqrt(800.0);
    CHECK_THAT(p.s1, WithinRel(10.0 + r, 1e-12));
    CHECK_THAT(p.s2, WithinRel(5.0, 1e-12));
    CHECK_THAT(p.s3, WithinRel(10.0 - r, 1e-12));
    CHECK_THAT(p.angle, WithinRel(0.5 * std::atan2(20.0, 20.0), 1e-12));
    CHECK_THAT(fem::core::tresca(s), WithinRel(2.0 * r, 1e-12));

    // The direction of s1 is an eigenvector.
    const double c = std::cos(p.angle);
    const double sn = std::sin(p.angle);
    CHECK_THAT(s.xx * c + s.xy * sn, WithinRel(p.s1 * c, 1e-12));
    CHECK_THAT(s.xy * c + s.yy * sn, WithinRel(p.s1 * sn, 1e-12));

    // An out-of-plane stress larger than both.
    const PlaneTensor z{.xx = 10.0, .yy = 20.0, .xy = 0.0, .zz = 50.0};
    const auto pz = fem::core::principal(z);
    CHECK_THAT(pz.s1, WithinRel(50.0, 1e-12));
    CHECK_THAT(pz.s2, WithinRel(20.0, 1e-12));
    CHECK_THAT(pz.s3, WithinRel(10.0, 1e-12));
    CHECK_THAT(pz.angle, WithinRel(std::numbers::pi / 2.0, 1e-12));
    CHECK_THAT(fem::core::tresca(z), WithinRel(40.0, 1e-12));
    // sqrt(0.5 (100 + 900 + 1600)).
    CHECK_THAT(fem::core::vonMises(z), WithinRel(std::sqrt(1300.0), 1e-12));
}

TEST_CASE("elasticity matrices", "[plane][tensor]")
{
    const double e = 210000.0;
    const double nu = 0.3;

    const auto ps = fem::core::elasticity(PlaneState::PlaneStress, e, nu);
    const double c = e / (1.0 - nu * nu);
    CHECK_THAT(ps(0, 0), WithinRel(c, 1e-14));
    CHECK_THAT(ps(0, 1), WithinRel(c * nu, 1e-14));
    CHECK_THAT(ps(1, 0), WithinRel(c * nu, 1e-14));
    CHECK_THAT(ps(1, 1), WithinRel(c, 1e-14));
    CHECK_THAT(ps(2, 2), WithinRel(e / (2.0 * (1.0 + nu)), 1e-14));
    CHECK(ps.row(3).isZero(0.0));
    CHECK(ps.col(3).isZero(0.0));
    CHECK(ps(0, 2) == 0.0);

    const auto pe = fem::core::elasticity(PlaneState::PlaneStrain, e, nu);
    const double k = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
    CHECK_THAT(pe(0, 0), WithinRel(k * (1.0 - nu), 1e-14));
    CHECK_THAT(pe(0, 1), WithinRel(k * nu, 1e-14));
    CHECK_THAT(pe(1, 1), WithinRel(k * (1.0 - nu), 1e-14));
    CHECK_THAT(pe(2, 2), WithinRel(e / (2.0 * (1.0 + nu)), 1e-14));
    CHECK(pe.row(3).isZero(0.0));
    CHECK(pe.col(3).isZero(0.0));

    const auto ax = fem::core::elasticity(PlaneState::Axisymmetric, e, nu);
    CHECK(ax.topLeftCorner<3, 3>().isApprox(pe.topLeftCorner<3, 3>(), 1e-14));
    CHECK_THAT(ax(3, 3), WithinRel(k * (1.0 - nu), 1e-14));
    CHECK_THAT(ax(0, 3), WithinRel(k * nu, 1e-14));
    CHECK_THAT(ax(3, 1), WithinRel(k * nu, 1e-14));
    CHECK(ax(2, 3) == 0.0);
    CHECK(ax.isApprox(ax.transpose(), 0.0));

    // Plane stress: a uniaxial strain state sx = E eps when sy = 0.
    Eigen::Vector4d const eps(1e-3, -nu * 1e-3, 0.0, 0.0);
    const Eigen::Vector4d sigma = ps * eps;
    CHECK_THAT(sigma(0), WithinRel(e * 1e-3, 1e-12));
    CHECK_THAT(sigma(1), WithinAbs(0.0, 1e-9));
}

TEST_CASE("plane strain out-of-plane stress", "[plane][tensor]")
{
    const double e = 200.0;
    const double nu = 0.25;
    CHECK_THAT(fem::core::outOfPlaneStress(PlaneState::PlaneStrain, e, nu, 10.0, 30.0, 0.0),
               WithinRel(10.0, 1e-14));
    CHECK_THAT(fem::core::outOfPlaneStress(PlaneState::PlaneStrain, e, nu, 10.0, 30.0, 0.01),
               WithinRel(10.0 - 2.0, 1e-14));
    CHECK(fem::core::outOfPlaneStress(PlaneState::PlaneStress, e, nu, 10.0, 30.0, 0.01) == 0.0);
    CHECK(fem::core::outOfPlaneStress(PlaneState::Axisymmetric, e, nu, 10.0, 30.0, 0.01) == 0.0);

    // Consistent with the 3D law: eps_z = (sz - nu (sx + sy)) / E + alpha dT = 0.
    const auto d = fem::core::elasticity(PlaneState::PlaneStrain, e, nu);
    const Eigen::Vector4d sigma = d * Eigen::Vector4d(1e-3, 2e-3, 0.0, 0.0);
    const double sz =
        fem::core::outOfPlaneStress(PlaneState::PlaneStrain, e, nu, sigma(0), sigma(1), 0.0);
    const double ex = (sigma(0) - nu * (sigma(1) + sz)) / e;
    CHECK_THAT(ex, WithinRel(1e-3, 1e-12));
}
