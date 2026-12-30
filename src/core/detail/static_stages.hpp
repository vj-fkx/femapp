#pragma once

// The stages of the static analyses (design 008c §3, §5.5): the linear
// analysis of the 007 to 008b, and the second order and the buckling of the
// 008c, which assemble the same problem many times with the axial forces of
// a reference state.

#include "detail/model_validation.hpp"

#include <fem/core/assembler.hpp>
#include <fem/core/beam_element.hpp>
#include <fem/core/beam_iso.hpp>
#include <fem/core/beam_loads.hpp>
#include <fem/core/beam_state.hpp>
#include <fem/core/dof_map.hpp>
#include <fem/core/element_formulation.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/iterative_solver.hpp>
#include <fem/core/linear_solver.hpp>
#include <fem/core/modal_analysis.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/shell_element.hpp>
#include <fem/core/solid_element.hpp>
#include <fem/core/static_analysis.hpp>
#include <fem/core/truss_element.hpp>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace fem::core::detail {

// The beams of the model, per element (design 008 §5.6): data, span loads
// and flexible length; default values for elements that are not beams.
struct Beams
{
    std::vector<BeamData> data;
    std::vector<SpanLoads> loads;
    std::vector<double> length;
    std::vector<bool> exact; // the exact element of 008b (design 008b §5.3)
    // The isoparametric curved beams (design 008b §5.5).
    std::vector<IsoBeamData> iso;
    std::vector<bool> isIso;
};

// Feature 034: the forces at every dof, per DofIndex, known beforehand.
struct KnownForces
{
    Eigen::VectorXd reactions; // only read at the prescribed dofs
    Eigen::VectorXd applied;   // the loads
};

// A validated model ready to assemble and solve. The formulations refer to
// the data it holds, so it is neither copied nor moved.
class StaticProblem
{
public:
    // Validates the model (failing with its issues, one per line) and sets
    // up the bars, the beams, the dofs and the nodal loads. With
    // `secondOrder` (feature 008c) the straight beams use the exact element,
    // which takes the reference axial force.
    [[nodiscard]] static Expected<std::unique_ptr<StaticProblem>>
    prepare(const Model& model, const StaticOptions& options, bool secondOrder);

    StaticProblem(const StaticProblem&) = delete;
    StaticProblem& operator=(const StaticProblem&) = delete;
    StaticProblem(StaticProblem&&) = delete;
    StaticProblem& operator=(StaticProblem&&) = delete;
    ~StaticProblem();

    [[nodiscard]] const Mesh& mesh() const { return *m_model.mesh; }
    [[nodiscard]] const DofMap& dofs() const { return m_dofs; }
    [[nodiscard]] std::span<const ElementSet> sets() const { return m_sets; }
    [[nodiscard]] int threads() const { return m_options.threads; }
    // Feature 025: whether some 3D element takes part (REQ-025-17).
    [[nodiscard]] bool hasSolids() const { return !m_solidMembers.empty(); }
    // Feature 036: whether some beam or shell does.
    [[nodiscard]] bool hasRotations() const
    {
        return m_validation.tables.hasBeams || !m_shellMembers.empty();
    }

    // REQ-033-12: what each element is in the analysis.
    [[nodiscard]] std::vector<ElementRole> roles() const;

    // The matrix and the load vector on the free dofs; the negative pivots
    // of the elements' internal condensations go to negativePivots().
    [[nodiscard]] Expected<AssembledSystem>
    assemble(Eigen::VectorXd* applied = nullptr) const; // `applied`: see core::assemble()
    // REQ-032-09: every material in use has its density (zero is one), and
    // there is some mass, of the elements or of the nodes (REQ-033-09).
    [[nodiscard]] Expected<void> checkMass() const;
    // REQ-032-08: the mass on the free dofs, after checkMass().
    [[nodiscard]] Expected<SparseMatrix> assembleMass(MassKind kind) const;
    // REQ-033-06: M v for each column of `values`, per DofIndex, the
    // prescribed dofs and the nodal masses too.
    [[nodiscard]] Expected<Eigen::MatrixXd> massTimes(MassKind kind,
                                                      const Eigen::MatrixXd& values) const;
    // REQ-007-15: free dofs without stiffness, all of them.
    [[nodiscard]] Expected<void> checkDiagonal(const SparseMatrix& matrix) const;
    // REQ-008d-18: the hint for a twist without stiffness at a node where
    // the warping of every beam with warping is free, or empty.
    [[nodiscard]] std::string warpingHint(const Eigen::VectorXd& diagonal, double largest) const;
    // "the node 12 in v" for an equation of the system.
    [[nodiscard]] std::string equationLabel(std::int32_t equation) const;
    // "the node 12 in v" for a dof.
    [[nodiscard]] std::string dofLabel(DofIndex dof) const;
    // The values of all dofs from those of the free ones; the prescribed
    // ones at their values, or at zero (a buckling mode).
    [[nodiscard]] Eigen::VectorXd valuesOf(const Eigen::VectorXd& free,
                                           bool prescribed = true) const;
    // Displacements, reactions and the forces of every bar; without
    // `loaded`, without the loads (the shape of a buckling mode). With
    // `shapeOnly` (feature 033), without the reactions and the stresses of
    // the 2D and 3D elements either. With `known` (feature 034), its
    // reactions and loads instead of those of the elements. With `loads`
    // (feature 038), the load vector that assemble() gave, not made again.
    [[nodiscard]] Expected<StaticResult> recover(const Eigen::VectorXd& values, bool loaded = true,
                                                 bool shapeOnly = false,
                                                 const KnownForces* known = nullptr,
                                                 const Eigen::VectorXd* loads = nullptr) const;

    // Feature 034 (design 034 §4.1, 4.6). The load vector over every dof, the
    // settlements apart.
    [[nodiscard]] Expected<Eigen::VectorXd> loadVector() const;
    // The rows of the supports of the stiffness, or of the mass with the
    // nodal ones: see prescribedRows().
    [[nodiscard]] Expected<RowMatrix> supportRows(std::optional<MassKind> mass) const;
    // Replaces the loads by the sum of those of `parts`, problems of the same
    // structure, each times its factor: the ones of an instant.
    void combineLoads(const std::vector<std::unique_ptr<StaticProblem>>& parts,
                      std::span<const double> factors);
    // Whether some truss or beam takes part. Without any, an instant of a
    // transient analysis goes without the empty places of the beams, which
    // take more than the stresses of a solid.
    [[nodiscard]] bool hasBars() const;
    // The memory a result of recover() takes with these loads, in bytes;
    // without bars, without the places of the beams.
    [[nodiscard]] std::int64_t resultBytes() const;

    // Feature 008c: the sum of the negative pivots of the elements in the
    // last assembly, and the element with the most (-1 if none).
    [[nodiscard]] std::int64_t negativePivots() const;
    [[nodiscard]] ElementIndex unstableElement() const;

    // Features 008c, 008d (design 008c §5.2, 008d §5.4): the internal forces
    // of every bar of the solution `values`, per element (inactive for the
    // others), and the reference state of the next assemblies.
    [[nodiscard]] std::vector<ReferenceProfile> profilesOf(const Eigen::VectorXd& values) const;
    void setReference(const std::vector<ReferenceProfile>& profiles);

    // Feature 008c: the negative pivots of each element in the last
    // assembly, and the shape of an exact bar buckling with its nodes held
    // at the present axial forces, with its largest displacement 1 (design
    // 008c §5.6); nothing for other elements.
    [[nodiscard]] const std::vector<int>& elementNegativePivots() const { return m_negative; }
    [[nodiscard]] std::optional<BeamResult> internalMode(ElementIndex element) const;
    // Feature 008d (T18b, ADR 0007 addendum): the negative pivots inside one
    // exact bar with the reference state `reference`, without assembling
    // the problem; 0 for the other elements.
    [[nodiscard]] int internalCount(ElementIndex element, const ReferenceProfile& reference) const;

private:
    StaticProblem(const Model& model, StaticOptions options);
    // The values of the element's dofs, node by node in its order.
    [[nodiscard]] std::vector<double> nodeValues(ElementIndex element, int nodes,
                                                 const Eigen::VectorXd& values) const;

    const Model& m_model;
    StaticOptions m_options;
    Validation m_validation;
    std::vector<BarData> m_bars;
    Beams m_beams;
    std::vector<ElementKind> m_kindOf;
    std::array<std::vector<ElementIndex>, 4> m_members; // in ElementKind order
    std::vector<std::vector<ElementIndex>> m_exactMembers;
    std::vector<std::vector<ElementIndex>> m_isoMembers;
    std::vector<std::unique_ptr<ElementFormulation>> m_formulations;
    std::vector<ElementSet> m_sets;
    DofMap m_dofs;
    std::vector<NodalLoad> m_loads;
    std::vector<DofIndex> m_dofOfEquation;
    // Feature 024: the data of the 2D elements (per element), their set,
    // and the stiffness of the nodal springs per DofIndex (REQ-024-14).
    std::vector<PlaneData> m_planes;
    std::vector<ElementIndex> m_planeMembers;
    std::vector<double> m_springs;
    std::vector<double> m_masses; // per DofIndex: the nodal masses (REQ-033-09)
    // Feature 025: the data of the 3D elements (per element) and their set.
    std::vector<SolidData> m_solids;
    std::vector<ElementIndex> m_solidMembers;
    // Feature 035: the same for the shells.
    std::vector<ShellData> m_shells;
    std::vector<ElementIndex> m_shellMembers;
    mutable std::vector<int> m_negative; // per element, written by the exact elements
};

// REQ-025-17, REQ-038-08: whether the analysis takes the iterative solver for
// this matrix (or one with the same pattern). `direct`, if given, receives the
// direct solver with the analysis that the answer took, if any.
[[nodiscard]] bool useIterative(const StaticProblem& problem, const StaticOptions& options,
                                const SparseMatrix& matrix,
                                std::unique_ptr<SparseCholesky>* direct = nullptr);
// The threads of the analysis (REQ-038-11).
[[nodiscard]] int threadsOf(const StaticOptions& options);

// Feature 038: the blocks of the iterative solver for the free dofs.
[[nodiscard]] BlockLayout blockLayout(const StaticProblem& problem);

// The solver of the static problem, ready to solve(): direct or iterative.
// A mechanism fails with its node and direction (REQ-007-15, REQ-025-19).
// options.solver is Direct or Iterative, or Auto to choose here; `direct`: see
// useIterative().
[[nodiscard]] Expected<std::unique_ptr<LinearSolver>>
factorizeStatic(const Model& model, const StaticProblem& problem, const SparseMatrix& matrix,
                const StaticOptions& options, std::unique_ptr<SparseCholesky> direct = nullptr);
// solve() of that solver, with its failures explained the same way.
[[nodiscard]] Expected<Eigen::VectorXd> solveStatic(const Model& model,
                                                    const StaticProblem& problem,
                                                    const LinearSolver& solver,
                                                    const Eigen::VectorXd& rhs);

} // namespace fem::core::detail
