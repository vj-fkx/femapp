#include <fem/core/shell.hpp>

#include <Eigen/Geometry>
#include <cmath>

namespace fem::core {

namespace {

constexpr double kAlongNormal = 0.01; // the sine of 0.6 degrees

double heightOf(double thickness, ShellSide side) noexcept
{
    switch (side) {
    case ShellSide::Top:
        return 0.5 * thickness;
    case ShellSide::Bottom:
        return -0.5 * thickness;
    case ShellSide::Middle:
        break;
    }
    return 0.0;
}

} // namespace

Eigen::Vector3d ShellFrame::y() const
{
    return normal.cross(x);
}

ShellFrame shellFrame(const Eigen::Vector3d& normal,
                      const std::optional<Eigen::Vector3d>& reference)
{
    const auto tangent = [&normal](const Eigen::Vector3d& v) -> Eigen::Vector3d {
        return v - v.dot(normal) * normal;
    };
    Eigen::Vector3d wanted = Eigen::Vector3d::UnitX();
    if (reference && reference->norm() > 0.0) {
        wanted = reference->normalized();
    }
    Eigen::Vector3d x = tangent(wanted);
    if (x.norm() < kAlongNormal) {
        const bool alongY = std::abs(wanted.y()) > 0.5;
        x = tangent(alongY ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitY());
    }
    return {.x = x.normalized(), .normal = normal};
}

PlaneTensor surfaceStress(const ShellTensor& forces, double thickness, ShellSide side) noexcept
{
    const double z = heightOf(thickness, side);
    const double membrane = 1.0 / thickness;
    const double bending = 12.0 * z / (thickness * thickness * thickness);
    return {.xx = (forces.nxx * membrane) + (forces.mxx * bending),
            .yy = (forces.nyy * membrane) + (forces.myy * bending),
            .xy = (forces.nxy * membrane) + (forces.mxy * bending),
            .zz = 0.0};
}

PlaneTensor surfaceStrain(const ShellTensor& strains, double thickness, ShellSide side) noexcept
{
    const double z = heightOf(thickness, side);
    return {.xx = strains.nxx + (z * strains.mxx),
            .yy = strains.nyy + (z * strains.myy),
            .xy = strains.nxy + (z * strains.mxy),
            .zz = 0.0};
}

} // namespace fem::core
