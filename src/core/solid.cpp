#include <fem/core/solid.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace fem::core {

// REQ-025-21: the eigenvalues of the symmetric 3 x 3 stress tensor in closed
// form (the trigonometric solution of the characteristic cubic, Smith 1961),
// sorted s1 >= s2 >= s3.
Principal3 principal(const SolidTensor& stress) noexcept
{
    const double offDiagonal =
        stress.xy * stress.xy + stress.yz * stress.yz + stress.zx * stress.zx;
    const double mean = (stress.xx + stress.yy + stress.zz) / 3.0;
    const double dx = stress.xx - mean;
    const double dy = stress.yy - mean;
    const double dz = stress.zz - mean;
    const double p2 = dx * dx + dy * dy + dz * dz + 2.0 * offDiagonal;
    if (!(p2 > 0.0)) {
        return {.s1 = mean, .s2 = mean, .s3 = mean};
    }
    if (offDiagonal == 0.0) {
        std::array<double, 3> values = {stress.xx, stress.yy, stress.zz};
        std::ranges::sort(values, [](double a, double b) { return a > b; });
        return {.s1 = values[0], .s2 = values[1], .s3 = values[2]};
    }
    // B = (A - mean I) / p has eigenvalues 2 cos(phi + 2 pi k / 3), with
    // cos(3 phi) = det(B) / 2.
    const double p = std::sqrt(p2 / 6.0);
    const double bx = dx / p;
    const double by = dy / p;
    const double bz = dz / p;
    const double bxy = stress.xy / p;
    const double byz = stress.yz / p;
    const double bzx = stress.zx / p;
    const double det =
        bx * (by * bz - byz * byz) - bxy * (bxy * bz - byz * bzx) + bzx * (bxy * byz - by * bzx);
    const double r = std::clamp(0.5 * det, -1.0, 1.0);
    const double phi = std::acos(r) / 3.0;
    const double s1 = mean + 2.0 * p * std::cos(phi);
    const double s3 = mean + 2.0 * p * std::cos(phi + 2.0 * std::numbers::pi / 3.0);
    const double s2 = 3.0 * mean - s1 - s3;
    std::array<double, 3> values = {s1, s2, s3};
    std::ranges::sort(values, [](double a, double b) { return a > b; });
    return {.s1 = values[0], .s2 = values[1], .s3 = values[2]};
}

// REQ-025-21.
double vonMises(const SolidTensor& stress) noexcept
{
    const double dxy = stress.xx - stress.yy;
    const double dyz = stress.yy - stress.zz;
    const double dzx = stress.zz - stress.xx;
    const double shear = stress.xy * stress.xy + stress.yz * stress.yz + stress.zx * stress.zx;
    return std::sqrt(0.5 * (dxy * dxy + dyz * dyz + dzx * dzx) + 3.0 * shear);
}

double tresca(const SolidTensor& stress) noexcept
{
    const Principal3 p = principal(stress);
    return p.s1 - p.s3;
}

// REQ-025-01: design 025 §5.1.
Eigen::Matrix<double, 6, 6> elasticity3d(double youngsModulus, double poissonsRatio) noexcept
{
    const double e = youngsModulus;
    const double nu = poissonsRatio;
    const double c = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
    Eigen::Matrix<double, 6, 6> d = Eigen::Matrix<double, 6, 6>::Zero();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            d(i, j) = c * (i == j ? 1.0 - nu : nu);
        }
    }
    const double g = e / (2.0 * (1.0 + nu));
    for (int i = 3; i < 6; ++i) {
        d(i, i) = g;
    }
    return d;
}

} // namespace fem::core
