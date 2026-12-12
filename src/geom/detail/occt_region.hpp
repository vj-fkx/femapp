#pragma once

// Feature 019, T17 and T18 (design §5.8, ADR 0017): the regions through
// OpenCASCADE. This header has no OpenCASCADE type, so that the tests can
// reach it; the faces live in occt_region.cpp.

#include <fem/geom/region.hpp>

#include <tl/expected.hpp>

#include <span>
#include <vector>

namespace fem::geom::detail {

// The region made a TopoDS_Face and back (design §5.8, steps 2 and 4): the
// same kinds of edges, the same ends and the same signed area. std::nullopt
// when OpenCASCADE refuses the face.
[[nodiscard]] std::optional<RegionEntity> throughOcct(const RegionEntity& region, double tol);

// Design §5.8, steps 3 to 5, on coplanar regions that face the same way:
// the faces of `first` against those of `second` (Union with an empty
// `second` fuses the faces of `first`).
[[nodiscard]] tl::expected<std::vector<RegionEntity>, BooleanProblem>
occtBoolean(RegionBoolean op, std::span<const RegionEntity> first,
            std::span<const RegionEntity> second, double tol);

} // namespace fem::geom::detail
