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

} // namespace fem::mesher::detail
