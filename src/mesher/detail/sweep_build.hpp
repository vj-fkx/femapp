#pragma once

// Feature 026 (design §5.5 to §5.7): the mesh of a plan that is already made,
// apart from meshSweeps for the tests.

#include "detail/sweep_plan.hpp"

#include <fem/mesher/mesh_progress.hpp>
#include <fem/mesher/sweep_mesher.hpp>

#include <tl/expected.hpp>

#include <span>

namespace fem::mesher::detail {

// `plan` is the one of `items`. As meshSweeps, from its sections on.
[[nodiscard]] tl::expected<SweepMesh, SweepError> meshPlan(std::span<const SweepItem> items,
                                                           const SweepPlan& plan,
                                                           const SweepOptions& options,
                                                           const MeshProgress& progress = {});

} // namespace fem::mesher::detail
