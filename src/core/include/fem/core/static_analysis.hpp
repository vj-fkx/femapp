#pragma once

#include <fem/core/beam_result.hpp>
#include <fem/core/element_tensors.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/model.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/run_control.hpp>
#include <fem/core/solid_element.hpp>
#include <fem/core/sparse_accelerator.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fem::core {

// A problem that keeps a model from being solved: a full sentence that names
// the item involved (REQ-007-14).
struct ModelIssue
{
    std::string message;
    // REQ-025-08: a warning does not keep the model from being solved (3D
    // elements without an assignment, left out of the analysis).
    bool warning = false;
};

// REQ-007-09, 10, 14: every problem found, in model order; the model can be
// solved when all of them are warnings. Elements of dimension 0 (points)
// need no assignment: they only define groups of nodes.
[[nodiscard]] std::vector<ModelIssue> validate(const Model& model);

// REQ-036-02, 10: the nodes of bars and shells that the solid connections of
// the model join to 3D elements, increasing; none when it cannot be solved.
[[nodiscard]] std::vector<NodeIndex> connectedNodes(const Model& model);

// REQ-007-12, 008-21: displacements and reactions per node, forces per bar.
struct StaticResult
{
    std::shared_ptr<const Mesh> mesh;
    std::vector<Eigen::Vector3d> displacements;   // per node: u, v, w (0 without dof)
    std::vector<Eigen::Vector3d> reactions;       // per node: 0 where free
    std::vector<Eigen::Vector3d> rotations;       // per node: rx, ry, rz (0 without dof)
    std::vector<Eigen::Vector3d> reactionMoments; // per node: 0 where free
    // REQ-008d-07: per node, the warping (rate of twist) and the reaction
    // bimoment where it is restrained; 0 without the dof.
    std::vector<double> warping;
    std::vector<double> reactionBimoments;
    // Per element; NaN for elements that are not bars. For beams, at the
    // start of the flexible length.
    std::vector<double> axialForce; // N, tension positive
    std::vector<double> strain;     // mechanical: N / EA
    std::vector<double> stress;     // N / A
    // Per element: the forces along each beam; empty for the others.
    std::vector<std::optional<BeamResult>> beams;
    // REQ-011-13: the resultant of the loads (the assembled load vector
    // summed over the u, v, w dofs, settlements apart), which the reactions
    // balance; zero for a buckling mode.
    Eigen::Vector3d appliedForce = Eigen::Vector3d::Zero();
    // Feature 024: per element, the stresses of the 2D elements at all their
    // nodes (an empty range for the others, ADR 0027); per node, the forces and moments on the
    // springs (nodal and of the sides, REQ-024-14); the state of the 2D elements, if any.
    PlaneTensors planes;
    std::vector<Eigen::Vector3d> springForces;
    std::vector<Eigen::Vector3d> springMoments;
    std::optional<PlaneState> planeState;
    // REQ-024-18: per element, the index of its PlaneAssignment (-1 for the
    // others): nodal averages do not mix assignments.
    std::vector<std::int32_t> planeGroup;
    // Feature 025: per element, the stresses of the 3D elements at all their
    // nodes (an empty range for the others) and the index of its SolidAssignment (-1 for the
    // others).
    SolidTensors solids;
    std::vector<std::int32_t> solidGroup;
    // Feature 035: per element, the internal forces (`stress`) and the
    // generalized strains of the shells at all their nodes; the index of its
    // ShellAssignment (-1 for the others); its thickness and its axes at the
    // centre. The last three are empty without shells.
    ShellTensors shells;
    std::vector<std::int32_t> shellGroup;
    std::vector<double> shellThickness;
    std::vector<ShellFrame> shellFrames;
    // REQ-025-20: the solver used and the time of each stage.
    struct SolverReport
    {
        bool iterative = false;
        std::int64_t dofs = 0;
        int iterations = 0;
        double residual = 0.0;
        double assembly = 0.0; // seconds
        double factorization = 0.0;
        double solution = 0.0;
        double recovery = 0.0;
        // REQ-038-11: the graphics card that solved it, or empty: the
        // processor, and why the card did not, if there was one to use.
        // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
        std::string device{};
        std::string fallback{};
        // NOLINTEND(readability-redundant-member-init)
        int threads = 0;
        std::int64_t factorBytes = 0; // of the direct solver
    } solver;
};

// REQ-025-17: the linear solver of an analysis. Auto (REQ-038-08): the direct
// one, but for models with 3D elements only where it costs too much.
enum class SolverKind : std::uint8_t { Auto, Direct, Iterative };
// Below this many free dofs Auto takes the direct one without asking.
inline constexpr std::int64_t kIterativeThreshold = 5000;
// And above it, up to this many operations of the factorization: about 2 s on
// six cores (feature 038, a cube of 70 000 dofs), if its memory is free.
inline constexpr double kDirectOperations = 2e11;
// Feature 036: Auto takes the direct one for every model that also has beams
// or shells, however large. The conjugate gradients may be faster there
// (bench_mixed, 97 000 free dofs: 12 s against 95 s), but do not converge with
// a thin shell.

struct StaticOptions
{
    int threads = 0;      // 0: all cores; 1: sequential
    RunControl control{}; // REQ-011-09; second order and buckling carry it in `base`
    // REQ-025-16, 17: the solver and the options of the iterative one.
    SolverKind solver = SolverKind::Auto;
    double tolerance = 1e-8;
    int maxIterations = 0; // 0: automatic
    // REQ-038-04, 10: where the iterative solver works when it can.
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::shared_ptr<SparseAccelerator> accelerator{};
    double directOperations = kDirectOperations; // Auto: the most for the direct solver
};

// REQ-007-12, 13, 15: linear static analysis of the model, which is only
// read. Fails with the issues of validate() (one per line) or with the node
// and direction of a mechanism.
[[nodiscard]] Expected<StaticResult> runLinearStatic(const Model& model,
                                                     const StaticOptions& options = {});

} // namespace fem::core
