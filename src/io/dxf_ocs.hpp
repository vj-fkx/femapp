#pragma once

// Feature 020 (design §5.5; REQ-020-16, 18): the object coordinate system of
// a DXF entity (the arbitrary axis of its extrusion) and the placement of
// the entities of a block by an INSERT.

#include <fem/geom/drawing.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace fem::io::detail {

using geom::Vec3;

// A point of the OCS of `extrusion` in the WCS, and back.
[[nodiscard]] Vec3 ocsToWcs(const Vec3& point, const Vec3& extrusion);
[[nodiscard]] Vec3 wcsToOcs(const Vec3& point, const Vec3& extrusion);

// An affine map of the WCS: p -> linear * p + offset.
struct DxfTransform
{
    Eigen::Matrix3d linear = Eigen::Matrix3d::Identity();
    Vec3 offset = Vec3::Zero();

    [[nodiscard]] Vec3 point(const Vec3& p) const { return (linear * p) + offset; }
    [[nodiscard]] Vec3 vector(const Vec3& v) const { return linear * v; }
    // This map after `inner`: p -> this(inner(p)).
    [[nodiscard]] DxfTransform after(const DxfTransform& inner) const;
    [[nodiscard]] bool identity() const;
    // The scales are those of a mirror (an odd count of negative ones).
    [[nodiscard]] bool mirrors() const { return linear.determinant() < 0.0; }
};

// The map of an INSERT: the block (base point `base`) scaled by `scale`,
// rotated by `rotation` (radians) about the extrusion, moved to `at` (in
// the OCS of `extrusion`).
[[nodiscard]] DxfTransform insertTransform(const Vec3& at, const Vec3& scale, double rotation,
                                           const Vec3& base, const Vec3& extrusion);

} // namespace fem::io::detail
