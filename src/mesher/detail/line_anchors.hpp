#pragma once

// Feature 021 (design §5.7): the nodes of the region borders handed to the
// bars, inside mesher only.

#include <fem/geom/drawing.hpp>
#include <fem/mesher/line_mesher.hpp>

#include <tl/expected.hpp>

#include <cstdint>
#include <utility>
#include <vector>

namespace fem::mesher::detail {

struct LineAnchors
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    // REQ-021-11: they split the pieces of the bars as points do (REQ-009-03),
    // without a split in the report.
    std::vector<geom::Vec3> nodes{};
    // Neighbouring anchors of one side (indices in `nodes`): a stretch of a
    // bar between them is one element.
    std::vector<std::pair<std::int32_t, std::int32_t>> whole{};
    // NOLINTEND(readability-redundant-member-init)
    // Points only, or nothing, is not an error (the regions are the mesh).
    bool allowNoPieces = false;
};

// meshLines with `anchors`; meshLines(d, o) is meshLinesAnchored(d, o, {}).
[[nodiscard]] tl::expected<LineMeshResult, LineMeshError>
meshLinesAnchored(const geom::Drawing& drawing, const LineMeshOptions& options,
                  const LineAnchors& anchors);

} // namespace fem::mesher::detail
