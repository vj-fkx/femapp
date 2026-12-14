#pragma once

// Feature 019b (design §5.2): the core of buildRegions (019), on entities
// that need not be in a drawing and with the tolerance given; profileOf
// makes the region of one curve with it.

#include <fem/geom/drawing.hpp>
#include <fem/geom/region.hpp>

#include <span>

namespace fem::geom::detail {

[[nodiscard]] RegionBuild buildRegions(std::span<const Entity* const> entities, const Vec3& facing,
                                       double tol);

} // namespace fem::geom::detail
