#pragma once

#include <fem/geom/drawing.hpp>

namespace fem::geom {

// The axes of a plane (feature 016, design §5.1): x and y in the plane, z its
// unit normal; orthonormal and right-handed.
struct PlaneFrame
{
    Vec3 x = Vec3::UnitX();
    Vec3 y = Vec3::UnitY();
    Vec3 z = Vec3::UnitZ();
};

// REQ-016-01, 02: the axes of the plane of `normal` by the arbitrary axis
// algorithm of DXF, so that angles mean what they mean in a DXF file:
// z = normal / |normal|; x = Wy x z when |z.x| < 1/64 and |z.y| < 1/64, else
// Wz x z (normalized); y = z x x. With +Z, x is +X and y is +Y. `normal` must
// not be zero.
[[nodiscard]] PlaneFrame planeFrame(const Vec3& normal);

} // namespace fem::geom
