#pragma once

// Feature 021 (design §4): progress and cancellation of a mesh generation.

#include <functional>
#include <stop_token>

namespace fem::mesher {

struct MeshProgress
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::function<void(double)> report{}; // 0..1, from any thread; may be empty
    std::stop_token stop{};
    // NOLINTEND(readability-redundant-member-init)
};

} // namespace fem::mesher
