#include "dxf_ocs.hpp"

#include <fem/geom/plane_frame.hpp>

#include <Eigen/Geometry>
#include <cmath>

// Feature 020 (design §5.5): the OCS and the INSERT maps.

namespace fem::io::detail {

namespace {

[[nodiscard]] Eigen::Matrix3d frameOf(const Vec3& extrusion)
{
    const Vec3 normal = extrusion.norm() > 0.0 ? extrusion : Vec3::UnitZ();
    const geom::PlaneFrame f = geom::planeFrame(normal);
    Eigen::Matrix3d m;
    m.col(0) = f.x;
    m.col(1) = f.y;
    m.col(2) = f.z;
    return m;
}

} // namespace

Vec3 ocsToWcs(const Vec3& point, const Vec3& extrusion)
{
    return frameOf(extrusion) * point;
}

Vec3 wcsToOcs(const Vec3& point, const Vec3& extrusion)
{
    return frameOf(extrusion).transpose() * point;
}

DxfTransform DxfTransform::after(const DxfTransform& inner) const
{
    return DxfTransform{.linear = linear * inner.linear,
                        .offset = (linear * inner.offset) + offset};
}

bool DxfTransform::identity() const
{
    return linear.isIdentity(0.0) && offset.isZero(0.0);
}

DxfTransform insertTransform(const Vec3& at, const Vec3& scale, double rotation, const Vec3& base,
                             const Vec3& extrusion)
{
    const Eigen::Matrix3d frame = frameOf(extrusion);
    const Eigen::Matrix3d turn = Eigen::AngleAxisd(rotation, Vec3::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d linear = frame * turn * scale.asDiagonal();
    return DxfTransform{.linear = linear, .offset = (frame * at) - (linear * base)};
}

} // namespace fem::io::detail
