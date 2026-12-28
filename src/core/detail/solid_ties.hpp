#pragma once

// Feature 036 (design 036 §4.1 to 4.3, ADR 0034): the nodes of bars and
// shells that follow the 3D elements they touch.

#include "detail/model_validation.hpp"

#include <fem/core/model.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace fem::core::detail {

struct SolidTies
{
    std::vector<NodeTie> ties;        // by node and dof
    std::vector<std::uint8_t> joined; // per node: 1 on a connection
    std::vector<std::string> errors;  // sentences without the label of the item
    std::vector<int> errorItems;      // per error, its connection
};

// The ties of Model::solidConnections, in a model without other problems. A
// node of several connections takes the first of: a rigid one that names it,
// a hinge that names it, one of all bars and shells.
[[nodiscard]] SolidTies solidTies(const Model& model, const ValidationTables& tables);

} // namespace fem::core::detail
