#include <fem/core/plane.hpp>

#include <algorithm>
#include <cmath>

namespace fem::core {

// REQ-024-05: the in-plane principal stresses from Mohr's circle, sorted with
// the out-of-plane one.
Principal principal(const PlaneTensor& stress) noexcept
{
    const double centre = 0.5 * (stress.xx + stress.yy);
    const double half = 0.5 * (stress.xx - stress.yy);
    const double radius = std::hypot(half, stress.xy);
    const double p1 = centre + radius;
    const double p2 = centre - radius;
    // atan2 is in (-pi, pi], so the angle of the larger one is in (-pi/2, pi/2].
    const double angle = radius > 0.0 ? 0.5 * std::atan2(stress.xy, half) : 0.0;
    std::array<double, 3> values = {p1, p2, stress.zz};
    std::ranges::sort(values, [](double a, double b) { return a > b; });
    return Principal{.s1 = values[0], .s2 = values[1], .s3 = values[2], .angle = angle};
}

// REQ-024-05: the 3D formula with sigma_z = zz.
double vonMises(const PlaneTensor& stress) noexcept
{
    const double dxy = stress.xx - stress.yy;
    const double dyz = stress.yy - stress.zz;
    const double dzx = stress.zz - stress.xx;
    return std::sqrt(0.5 * (dxy * dxy + dyz * dyz + dzx * dzx) + 3.0 * stress.xy * stress.xy);
}

double tresca(const PlaneTensor& stress) noexcept
{
    const Principal p = principal(stress);
    return p.s1 - p.s3;
}

// REQ-024-01: design 024 §5.1.
Eigen::Matrix4d elasticity(PlaneState state, double youngsModulus, double poissonsRatio) noexcept
{
    const double e = youngsModulus;
    const double nu = poissonsRatio;
    Eigen::Matrix4d d = Eigen::Matrix4d::Zero();
    if (state == PlaneState::PlaneStress) {
        const double c = e / (1.0 - nu * nu);
        d(0, 0) = c;
        d(1, 1) = c;
        d(0, 1) = c * nu;
        d(1, 0) = c * nu;
        d(2, 2) = c * 0.5 * (1.0 - nu);
        return d;
    }
    const double c = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
    const int normals = state == PlaneState::Axisymmetric ? 3 : 2;
    const std::array<int, 3> rows = {0, 1, 3};
    for (int i = 0; i < normals; ++i) {
        for (int j = 0; j < normals; ++j) {
            d(rows[static_cast<std::size_t>(i)], rows[static_cast<std::size_t>(j)]) =
                c * (i == j ? 1.0 - nu : nu);
        }
    }
    d(2, 2) = c * 0.5 * (1.0 - 2.0 * nu);
    return d;
}

double outOfPlaneStress(PlaneState state, double youngsModulus, double poissonsRatio, double sx,
                        double sy, double freeStrain) noexcept
{
    if (state != PlaneState::PlaneStrain) {
        return 0.0;
    }
    return poissonsRatio * (sx + sy) - youngsModulus * freeStrain;
}

} // namespace fem::core
