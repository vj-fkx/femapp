#pragma once

// Feature 021 (design §4): progress and cancellation of a mesh generation.
// Feature 023 (REQ-023-19): the stage.

#include <cstdint>
#include <functional>
#include <stop_token>

namespace fem::mesher {

enum class MeshStage : std::uint8_t { Bars, Regions, Solids, Quality, Scene };

struct MeshProgress
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::function<void(double)> report{}; // 0..1, from any thread; may be empty
    std::stop_token stop{};
    // The stage and, for Regions and Solids (026), those done of the total (0, 0
    // otherwise); from any thread; may be empty.
    std::function<void(MeshStage, int, int)> stage{};
    // NOLINTEND(readability-redundant-member-init)
};

} // namespace fem::mesher
