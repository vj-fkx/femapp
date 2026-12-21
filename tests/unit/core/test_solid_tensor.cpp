// REQ-025-01, 21: the 3D tensor: principal stresses, von Mises, Tresca and
// the isotropic constitutive matrix, against values by hand.

#include <fem/core/solid.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <Eigen/Dense>
#include <cmath>
#include <numbers>

using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;
using fem::core::SolidTensor;

TEST_CASE("3D principal stresses of diagonal and simple tensors", "[solid][tensor]")
{
    // Diagonal: only sorted.
    const auto d = fem::core::principal({.xx = 3.0, .yy = -1.0, .zz = 5.0});
    CHECK_THAT(d.s1, WithinAbs(5.0, 1e-12));
    CHECK_THAT(d.s2, WithinAbs(3.0, 1e-12));
    CHECK_THAT(d.s3, WithinAbs(-1.0, 1e-12));

    // [[1, 2, 0], [2, 1, 0], [0, 0, 5]]: 1 +- 2 and 5.
    const auto a = fem::core::principal({.xx = 1.0, .yy = 1.0, .zz = 5.0, .xy = 2.0});
    CHECK_THAT(a.s1, WithinAbs(5.0, 1e-12));
    CHECK_THAT(a.s2, WithinAbs(3.0, 1e-12));
    CHECK_THAT(a.s3, WithinAbs(-1.0, 1e-12));

    // [[2, 1, 1], [1, 2, 1], [1, 1, 2]]: 4, 1, 1 (a double root).
    const auto b =
        fem::core::principal({.xx = 2.0, .yy = 2.0, .zz = 2.0, .xy = 1.0, .yz = 1.0, .zx = 1.0});
    CHECK_THAT(b.s1, WithinAbs(4.0, 1e-12));
    CHECK_THAT(b.s2, WithinAbs(1.0, 1e-12));
    CHECK_THAT(b.s3, WithinAbs(1.0, 1e-12));

    // Hydrostatic: three equal roots.
    const auto h = fem::core::principal({.xx = -7.0, .yy = -7.0, .zz = -7.0});
    CHECK_THAT(h.s1, WithinAbs(-7.0, 1e-12));
    CHECK_THAT(h.s2, WithinAbs(-7.0, 1e-12));
    CHECK_THAT(h.s3, WithinAbs(-7.0, 1e-12));
    CHECK_THAT(fem::core::vonMises({.xx = -7.0, .yy = -7.0, .zz = -7.0}), WithinAbs(0.0, 1e-12));
}

TEST_CASE("3D principal stresses of a rotated tensor", "[solid][tensor]")
{
    // R diag(40, 10, -25) R^T with a general rotation.
    const Eigen::Matrix3d r =
        (Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 2.0, -0.5).normalized())).toRotationMatrix();
    const Eigen::Matrix3d s = r * Eigen::Vector3d(10.0, -25.0, 40.0).asDiagonal() * r.transpose();
    const SolidTensor t{
        .xx = s(0, 0), .yy = s(1, 1), .zz = s(2, 2), .xy = s(0, 1), .yz = s(1, 2), .zx = s(2, 0)};
    const auto p = fem::core::principal(t);
    CHECK_THAT(p.s1, WithinAbs(40.0, 1e-12 * 40.0));
    CHECK_THAT(p.s2, WithinAbs(10.0, 1e-12 * 40.0));
    CHECK_THAT(p.s3, WithinAbs(-25.0, 1e-12 * 40.0));
    CHECK_THAT(fem::core::tresca(t), WithinRel(65.0, 1e-12));
    // von Mises from the principal values.
    const double vm = std::sqrt(0.5 * (30.0 * 30.0 + 35.0 * 35.0 + 65.0 * 65.0));
    CHECK_THAT(fem::core::vonMises(t), WithinRel(vm, 1e-12));
}

TEST_CASE("3D von Mises and Tresca by hand", "[solid][tensor]")
{
    // Uniaxial.
    const SolidTensor u{.zz = -120.0};
    CHECK_THAT(fem::core::vonMises(u), WithinRel(120.0, 1e-12));
    CHECK_THAT(fem::core::tresca(u), WithinRel(120.0, 1e-12));
    // Pure shear in yz: s = +-tau, von Mises sqrt(3) tau, Tresca 2 tau.
    const SolidTensor shear{.yz = 30.0};
    const auto p = fem::core::principal(shear);
    CHECK_THAT(p.s1, WithinAbs(30.0, 1e-12));
    CHECK_THAT(p.s2, WithinAbs(0.0, 1e-12));
    CHECK_THAT(p.s3, WithinAbs(-30.0, 1e-12));
    CHECK_THAT(fem::core::vonMises(shear), WithinRel(30.0 * std::numbers::sqrt3, 1e-12));
    CHECK_THAT(fem::core::tresca(shear), WithinRel(60.0, 1e-12));
    // General: 0.5 ((1-2)^2 + (2-3)^2 + (3-1)^2) + 3 (4^2 + 5^2 + 6^2) = 234.
    const SolidTensor g{.xx = 1.0, .yy = 2.0, .zz = 3.0, .xy = 4.0, .yz = 5.0, .zx = 6.0};
    CHECK_THAT(fem::core::vonMises(g), WithinRel(std::sqrt(234.0), 1e-12));
}

TEST_CASE("isotropic 3D constitutive matrix", "[solid][tensor]")
{
    const double e = 210000.0;
    const double nu = 0.3;
    const auto d = fem::core::elasticity3d(e, nu);
    const double c = e / (1.3 * 0.4);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            CHECK_THAT(d(i, j), WithinRel(i == j ? 0.7 * c : 0.3 * c, 1e-12));
        }
        CHECK_THAT(d(i + 3, i + 3), WithinRel(e / 2.6, 1e-12));
    }
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j) {
            if ((i >= 3 || j >= 3) && i != j) {
                CHECK(d(i, j) == 0.0);
            }
        }
    }
    // Uniaxial stress: eps = (1, -nu, -nu) sigma / E gives (sigma, 0, 0).
    Eigen::Matrix<double, 6, 1> eps;
    eps << 1.0, -nu, -nu, 0.0, 0.0, 0.0;
    const Eigen::Matrix<double, 6, 1> sigma = d * (eps / e * 100.0);
    CHECK_THAT(sigma(0), WithinRel(100.0, 1e-12));
    CHECK_THAT(sigma(1), WithinAbs(0.0, 1e-12));
    CHECK_THAT(sigma(2), WithinAbs(0.0, 1e-12));
}
