#pragma once

// Feature 026 (design §5.7): overlaps and partial contacts between the items
// meshed, and what of the rest of the drawing touches them.

#include "detail/sweep_volume.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/mesher/sweep_mesher.hpp>

#include <cstddef>
#include <span>
#include <stop_token>
#include <vector>

namespace fem::mesher::detail {

// A point of the exact surface of an item, the middle of an element face
// that no other item has.
struct SurfaceProbe
{
    geom::Vec3 point = geom::Vec3::Zero();
    std::size_t item = 0;
};

// `volumes` and `ids` per item; `inside`: a point well inside each item (the
// middle of an element). A probe or an `inside` point Inside another item is
// an Overlap; a probe On one, a PartialContact. Each pair once (the overlap
// wins), in the order of the items; empty on `stop`.
[[nodiscard]] std::vector<SweepConflict> checkSweeps(std::span<const SweepVolume> volumes,
                                                     std::span<const geom::EntityId> ids,
                                                     std::span<const SurfaceProbe> probes,
                                                     std::span<const geom::Vec3> inside,
                                                     int threads, const std::stop_token& stop = {});

// REQ-026-16: the entities of `others` (points, bars, regions of `drawing`)
// that touch or cross an item, in the order given.
[[nodiscard]] std::vector<geom::EntityId> touchingSweeps(const geom::Drawing& drawing,
                                                         std::span<const geom::EntityId> others,
                                                         std::span<const SweepVolume> volumes,
                                                         double tolerance);

} // namespace fem::mesher::detail
