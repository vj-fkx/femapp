#pragma once

// Feature 026 (design §5.3 to §5.5): what each item is swept by, how many
// divisions each edge and each sweep has, and where each section comes from,
// so that the common faces get the same nodes.

#include "detail/sweep_volume.hpp"

#include <fem/mesher/sweep_mesher.hpp>

#include <tl/expected.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <stop_token>
#include <vector>

namespace fem::mesher::detail {

// A whole face common to two items of the plan.
struct SweepContact
{
    std::size_t first = 0; // items, first < second
    FaceId firstFace{};
    std::size_t second = 0;
    FaceId secondFace{};
};

struct PlannedItem
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::size_t mode = 0; // into SweepItem::modes
    // Per loop, per edge: the nodes of the edge by the fraction of its arc
    // length as it is walked, 0 and 1 included, growing (one on the axis too).
    std::vector<std::vector<std::vector<double>>> edges{};
    // The levels of the sweep, 0 and 1 included, growing. In a full turn 1 is
    // the level 0 again.
    std::vector<double> levels{};
    // NOLINTEND(readability-redundant-member-init)

    // Where the mesh of the section comes from (design §5.5).
    enum class Section : std::uint8_t {
        Own,  // section.mesh.method with `element`
        Cap,  // the cap `sourceFace` of `source` (an earlier item in `order`)
        Wall, // the grid of the wall `sourceFace` of `source` (any item: only
              // its edges and levels are needed)
    };
    Section section = Section::Own;
    std::size_t source = 0;
    FaceId sourceFace{}; // Start or End of `source`, or a wall of it
    // The common face is the end of this item, not its start.
    bool ownEnd = false;
    geom::RegionElement element = geom::RegionElement::Quad; // of the class
    std::size_t sectionClass = 0; // the same for the items with one section mesh
    bool propagated = false;      // SweepSummary::propagated
};

struct SweepPlan
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::vector<SweepVolume> volumes{}; // per item, of the mode chosen
    std::vector<PlannedItem> items{};
    std::vector<std::size_t> order{}; // the items, the sources of a Cap first
    std::vector<SweepContact> contacts{};
    // NOLINTEND(readability-redundant-member-init)
};

// The errors: conflicts of the kinds Divisions and Modes, or cancelled.
// Overlaps and partial contacts are found on the mesh (sweep_check.hpp).
[[nodiscard]] tl::expected<SweepPlan, SweepError> planSweeps(std::span<const SweepItem> items,
                                                             const SweepOptions& options,
                                                             const std::stop_token& stop = {});

} // namespace fem::mesher::detail
