#pragma once

#include <fem/core/dof_map.hpp>
#include <fem/core/element_formulation.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/run_control.hpp>

#include <Eigen/Core>
#include <Eigen/SparseCore>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace fem::core {

using SparseMatrix = Eigen::SparseMatrix<double, Eigen::ColMajor, std::int32_t>;

// REQ-006-14: a concentrated load on one dof.
struct NodalLoad
{
    NodeIndex node = 0;
    DofType type = DofType::U;
    double value = 0.0;
};

struct AssembledSystem
{
    SparseMatrix matrix; // free x free, lower triangle of the symmetric matrix
    Eigen::VectorXd rhs; // free: element vectors and loads, minus K_fp u_p
};

// REQ-006-12 to 14: assembles the elements of `sets` on the free dofs of
// `dofs`, in parallel by element colours (`threads` 0: all cores; 1:
// sequential). Loads on prescribed dofs only count for the reactions.
// REQ-011-09: with `control`, reports the Assembly fraction after each block
// of elements, skips the blocks after a cancellation and then returns
// makeCancelled(). With `applied`, also the load vector over every dof, as
// reactions() gives it (REQ-038-13).
[[nodiscard]] Expected<AssembledSystem> assemble(const Mesh& mesh, const DofMap& dofs,
                                                 std::span<const ElementSet> sets,
                                                 std::span<const NodalLoad> loads, int threads = 0,
                                                 const RunControl* control = nullptr,
                                                 Eigen::VectorXd* applied = nullptr);

// REQ-032-08: the mass matrix of `sets` on the free dofs of `dofs` (lower
// triangle), in parallel as assemble(), with the same `control`. A lumped
// mass only stores entries of one node (ADR 0030); the diagonal is always
// stored, also where it is zero.
[[nodiscard]] Expected<SparseMatrix> assembleMass(const Mesh& mesh, const DofMap& dofs,
                                                  std::span<const ElementSet> sets, MassKind kind,
                                                  int threads = 0,
                                                  const RunControl* control = nullptr);

// REQ-033-06: M v for each column v of `values`, over all dofs (rows per
// DofIndex), the prescribed ones too: their inertia counts for the
// participation of a mode. In parallel by colours, the same with any number
// of threads.
[[nodiscard]] Expected<Eigen::MatrixXd> massTimes(const Mesh& mesh, const DofMap& dofs,
                                                  std::span<const ElementSet> sets, MassKind kind,
                                                  const Eigen::MatrixXd& values, int threads = 0,
                                                  const RunControl* control = nullptr);

// REQ-032-10: the mass of the elements and its first moment (the integral of
// rho x), from their rigid motions in the consistent mass; prescribed dofs
// count too.
struct MassMoments
{
    double mass = 0.0;
    Eigen::Vector3d first = Eigen::Vector3d::Zero();
};
[[nodiscard]] Expected<MassMoments> massMoments(const Mesh& mesh, const DofMap& dofs,
                                                std::span<const ElementSet> sets, int threads = 0);

// REQ-006-17: K_e u_e - f_e summed over the elements at the prescribed dofs,
// minus the loads there: the reactions, per DofIndex (zero at free dofs).
// REQ-011-09: `control` as in assemble(), with the Recovery stage.
// REQ-011-13: with `applied`, also the element vectors and the loads at every
// dof, per DofIndex (the load vector before the supports, settlements apart).
[[nodiscard]] Expected<Eigen::VectorXd>
reactions(const Mesh& mesh, const DofMap& dofs, std::span<const ElementSet> sets,
          std::span<const NodalLoad> loads, const Eigen::VectorXd& values, int threads = 0,
          const RunControl* control = nullptr, Eigen::VectorXd* applied = nullptr);

// Feature 034 (REQ-034-09): the rows of the prescribed dofs of the stiffness,
// or of the mass with `mass`, against every dof (both per DofIndex; the rows
// of the free dofs are empty): the reactions of many instants without going
// through the elements again.
using RowMatrix = Eigen::SparseMatrix<double, Eigen::RowMajor, std::int32_t>;
[[nodiscard]] Expected<RowMatrix> prescribedRows(const Mesh& mesh, const DofMap& dofs,
                                                 std::span<const ElementSet> sets,
                                                 std::optional<MassKind> mass = std::nullopt,
                                                 const RunControl* control = nullptr);

// REQ-011-18: u_e^T K_e u_e of every element for the values of all dofs
// (per DofIndex), by ElementIndex; zero for the elements of no set. In
// parallel by colours; each element is computed on its own, so the result
// does not depend on `threads`.
[[nodiscard]] Expected<std::vector<double>> elementEnergies(const Mesh& mesh, const DofMap& dofs,
                                                            std::span<const ElementSet> sets,
                                                            const Eigen::VectorXd& values,
                                                            int threads = 0);

} // namespace fem::core
