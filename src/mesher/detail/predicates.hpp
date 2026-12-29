#pragma once

// Feature 022 (design §5.1, NFR-022-02): the exact orientation and in-circle
// tests, ported from J. R. Shewchuk's public-domain predicates.c
// ("Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric
// Predicates", 1997). Built without floating-point contraction.

#include <Eigen/Core>

namespace fem::mesher::detail {

using Vec2 = Eigen::Vector2d;

// Twice the signed area of a, b, c: > 0 when c is left of a -> b
// (counterclockwise), < 0 right, exactly 0 when collinear. Only the sign is
// exact.
[[nodiscard]] double orient2d(const Vec2& a, const Vec2& b, const Vec2& c) noexcept;

// > 0 when d is inside the circle through a, b, c (counterclockwise),
// < 0 outside, exactly 0 on it. Only the sign is exact.
[[nodiscard]] double incircle(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) noexcept;

// Feature 037 (REQ-037-08), the same in 3D.
using Vec3 = Eigen::Vector3d;

// Six times the volume of a, b, c, d: > 0 when d sees a, b, c
// counterclockwise from the other side, (b - a) x (c - a) . (d - a); exactly
// 0 when coplanar. Only the sign is exact.
[[nodiscard]] double orient3d(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) noexcept;

// > 0 when e is inside the sphere through a, b, c, d (orient3d > 0), < 0
// outside, exactly 0 on it. Only the sign is exact.
[[nodiscard]] double insphere(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
                              const Vec3& e) noexcept;

} // namespace fem::mesher::detail
