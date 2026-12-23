#pragma once

// Feature 021 (design §4): progress and cancellation of a mesh generation.
// Feature 023 (REQ-023-19): the stage.

#include <cstdint>
#include <functional>
#include <stop_token>

namespace fem::mesher {

// Surfaces (027) and Elevation (028, the mid-edge nodes of the quadratic
// elements) and Curving (029, the nodes moved onto the geometry) last, so
// that the values before keep their numbers.
enum class MeshStage : std::uint8_t {
    Bars,
    Regions,
    Solids,
    Quality,
    Scene,
    Surfaces,
    Elevation,
    Curving
};

struct MeshProgress
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::function<void(double)> report{}; // 0..1, from any thread; may be empty
    std::stop_token stop{};
    // The stage and, for Regions, Solids (026) and Surfaces (027, faces), those done of the total
    // (0, 0 otherwise); from any thread; may be empty.
    std::function<void(MeshStage, int, int)> stage{};
    // NOLINTEND(readability-redundant-member-init)
};

} // namespace fem::mesher
