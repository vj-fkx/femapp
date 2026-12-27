#pragma once

// Features 033, 034: the free vibration of a prepared problem, shared by the
// modal analysis and the modal superposition of the transient one.

#include "detail/lanczos.hpp"
#include "detail/static_stages.hpp"

#include <fem/core/assembler.hpp>
#include <fem/core/dof_map.hpp>
#include <fem/core/element_formulation.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/linear_solver.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/model.hpp>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace fem::core::detail {

// The free vibration problem, on the free dofs (lower triangles), and its
// factorized operator.
struct Vibration
{
    SparseMatrix stiffness;
    SparseMatrix mass;
    std::unique_ptr<LinearSolver> solver; // of stiffness - shift mass
    double shift = 0.0;
    bool iterative = false;
    int massless = 0; // motions without stiffness and mass, held
};

// A dof with neither stiffness nor mass (the rotation of a node where every
// bar is hinged) has no motion of its own: held, by a stiffness on its
// diagonal. The equations held.
std::vector<std::int32_t> holdEmptyDofs(SparseMatrix& stiffness, const SparseMatrix& mass);

// The natural modes: omega^2 increasing, and the shapes on the free dofs,
// orthonormal in the mass.
struct NaturalModes
{
    EigenPairs pairs;
    int rigid = 0; // the first ones, with omega^2 = 0
};

// REQ-033-03, 04: the first modes of `v`, whose empty dofs are held; what
// could not be confirmed goes to `note`.
[[nodiscard]] Expected<NaturalModes> naturalModes(const StaticProblem& problem, Vibration& v,
                                                  const ModalOptions& options, std::string& note);

// REQ-033-07: the model without its loads; the settlements at zero too, unless
// `settlements`.
[[nodiscard]] Model unloaded(const Model& model, bool settlements = false);

// REQ-033-06: the unit translations along x, y and z over all dofs, and the
// directions in which the model can translate as a whole.
[[nodiscard]] Eigen::MatrixXd translations(const DofMap& dofs);
[[nodiscard]] std::array<bool, 3> translatesAlong(const Model& model, const DofMap& dofs);

// "The model has 1 mechanism that moves no mass...", or empty.
[[nodiscard]] std::string masslessNote(int massless);

// Hz.
[[nodiscard]] double frequencyOf(double lambda);
[[nodiscard]] std::string number(double value); // %.6g
void addNote(std::string& note, const std::string& sentence);

} // namespace fem::core::detail
