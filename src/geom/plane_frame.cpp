#include <fem/geom/plane_frame.hpp>

#include <Eigen/Geometry>
#include <cassert>
#include <cmath>

namespace fem::geom {

namespace {

// The threshold of the DXF arbitrary axis algorithm.
constexpr double kArbitraryAxisLimit = 1.0 / 64.0;

} // namespace

PlaneFrame planeFrame(const Vec3& normal)
{
    assert(normal.norm() > 0.0);
    const Vec3 z = normal.normalized();
    const bool nearZ =
        std::abs(z.x()) < kArbitraryAxisLimit && std::abs(z.y()) < kArbitraryAxisLimit;
    const Vec3 x = (nearZ ? Vec3::UnitY() : Vec3::UnitZ()).cross(z).normalized();
    return {.x = x, .y = z.cross(x), .z = z};
}

} // namespace fem::geom
