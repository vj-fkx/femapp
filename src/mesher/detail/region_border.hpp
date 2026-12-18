#pragma once

// Feature 022 (design §5.4, §5.5, §5.7.4): the overlaps of the regions, the
// sides that a free Quad region shares with a structured one, and the
// border runs (and bars inside) of the free regions, divided once and
// shared, as the FreeInput of each.

#include <fem/geom/drawing.hpp>
#include <fem/mesher/free_mesher.hpp>
#include <fem/mesher/transfinite_mesher.hpp>

#include <tl/expected.hpp>

#include <array>
#include <cstddef>
#include <span>
#include <stop_token>
#include <utility>
#include <vector>

namespace fem::mesher::detail {

// A region of the drawing as the borders see it.
struct BorderRegion
{
    geom::EntityId id{};
    const geom::RegionEntity* region = nullptr;
    bool free = true;
    double size = 1.0; // h_r of a free region (REQ-022-02)
};

// REQ-022-14 (design §5.4): the pairs of regions that overlap, {first,
// second, a point}, first before second in `regions`.
[[nodiscard]] std::vector<DivisionConflict> findOverlaps(std::span<const BorderRegion> regions,
                                                         double tolerance, int threads = 0);

// Design §5.7.4: the sides (ends and middle) of the structured regions of
// `regions` (corners without a problem) that run along a loop of a free
// region of element Quad.
[[nodiscard]] std::vector<std::array<geom::Vec3, 3>>
evenSidesOf(std::span<const BorderRegion> regions, double tolerance);

// The free regions of `regions` as FreeInput (in the order of `regions`).
struct FreeBorders
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::vector<FreeInput> inputs{};
    std::vector<std::size_t> region{}; // the index in `regions` of each input
    // Per input, per input node: the (loop, edge) of the border through it.
    std::vector<std::vector<std::vector<std::pair<int, int>>>> nodeEdges{};
    // Per input: the runs of its loops (its bars are numbered after them).
    std::vector<int> loopRuns{};
    // The bars (lines and curves) that run inside a free region (REQ-022-13).
    std::vector<geom::EntityId> inside{};
    // NOLINTEND(readability-redundant-member-init)
};

// Design §5.4, §5.5: the runs of the loops of the free regions, cut at the
// vertices of the free regions, the ends of the structured sides, the ends,
// vertices and crossings of the bars and the points of the drawing on them;
// equal runs are one; a run on a structured side of `plan` takes its nodes
// (its ends pulled there first; one that cannot be is a PartialContact
// {free region, structured region, point}); the others are divided by the
// size fields of their regions (even with a Quad owner). The bars (`bars`:
// lines, curves and points of `drawing`) inside a free region are its
// constraints; its points inside, its nodes. The size fields are built on
// `threads` threads (0: all cores). REQ-023-20: on `stop`, an empty result
// (the caller checks the token).
[[nodiscard]] tl::expected<FreeBorders, std::vector<DivisionConflict>>
freeBorders(const geom::Drawing& drawing, std::span<const BorderRegion> regions,
            std::span<const geom::EntityId> bars, TransfinitePlan& plan, double tolerance,
            int threads = 1, const std::stop_token& stop = {});

} // namespace fem::mesher::detail
