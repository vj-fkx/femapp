#pragma once

#include <fem/core/beam_element.hpp>
#include <fem/core/beam_loads.hpp>
#include <fem/core/beam_result.hpp>

#include <Eigen/Core>
#include <array>
#include <optional>
#include <span>
#include <vector>

namespace fem::core {

// REQ-008b-08, 13: the exact beam of design 008b §5.3 integrates a linear
// system s' = A s + b(s) with A constant along the bar. Its states (14 for a
// 3D beam with warping) plus the augmented states of the loads (6 for a
// linear global load on an arc, 2 for a linear polynomial) fit in
// kMaxStates.
inline constexpr int kMaxStates = 20;

// Square, at most kMaxStates: on the stack, never on the heap.
using StateMatrix =
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, 0, kMaxStates, kMaxStates>;

// e^A, to the rounding error (Pade 13 with scaling and squaring, Higham 2005;
// Eigen's MatrixFunctions module, ADR 0006).
[[nodiscard]] StateMatrix matrixExponential(const StateMatrix& a);

// Feature 008d (design 008d §5.4): the internal forces at s of a straight
// bar from those at its start and its span loads times `factor`, by statics
// (the state equations without curvature, the concentrated loads as jumps).
[[nodiscard]] ReferencePoint straightStatics(const BeamData& beam, const SpanLoads& loads,
                                             const ReferencePoint& start, double s,
                                             double factor = 1.0);

// The reference state at s: by statics from its start on a straight bar
// (ReferenceProfile::statics), plus the samples' difference from the
// statics (feature 008d, T24b: the P-delta of the bar's own deflection);
// interpolated otherwise.
[[nodiscard]] ReferencePoint referenceAt(const BeamData& beam, const SpanLoads& loads, double s,
                                         double length);

// Dofs per end: 3 in the plane, 7 with warping, 6 otherwise.
[[nodiscard]] int stateDofs(const BeamData& beam, bool planar);

// The flexible length on its own, exact (design 008b §5.3): the stiffness
// on the local principal dofs of both ends at the centroid, and the
// equivalent loads of the span loads with both ends held (the counterpart
// of flexibleStiffness and equivalentLoads of the 008, which it reproduces
// for a straight bar without warping nor foundation). A curved bar has the
// constant turn rate BeamData::curvature; the dofs of each end are in the
// local axes at that end.
// Feature 008c: with the axial force of `beam.reference`, the second-order
// bar (design 008c §5.1), and the negative pivots met when condensing its
// parts, for the Sturm count (§5.4); kUnstableBar when the compression is
// beyond the shear buckling of any part (|N| near G As) or needs more
// parts than the bar allows.
inline constexpr int kUnstableBar = 1 << 20;
struct StateBarMatrices
{
    StateBarMatrix stiffness;
    StateBarVector loads;
    int negativePivots = 0;
};
[[nodiscard]] StateBarMatrices stateBarMatrices(const BeamData& beam, double length,
                                                const SpanLoads& loads, bool planar);

// REQ-032-04, 11 (design 032 §4.2): the consistent mass of the exact
// flexible length, on the dofs of stateBarMatrices: the integral of H^T
// diag(BeamData::mass) H with H the static field of the unloaded bar, without
// its reference state; and the stiffness of that bar.
struct StateBarMass
{
    StateBarMatrix stiffness;
    StateBarMatrix mass;
};
[[nodiscard]] StateBarMass stateBarMass(const BeamData& beam, double length, bool planar);

// REQ-008b-19: the state of the exact bar at s in [0, length], from the
// displacements of its ends (the local dofs of stateBarMatrices): exact,
// including the jumps at concentrated loads (`side`). In the principal
// local axes at s, on the centroid; the moment Mx is about the centroid.
struct BarState
{
    Eigen::Vector3d displacement = Eigen::Vector3d::Zero();
    Eigen::Vector3d rotation = Eigen::Vector3d::Zero();
    double warping = 0.0;                            // psi, the rate of twist
    Eigen::Vector3d force = Eigen::Vector3d::Zero(); // N, Vy, Vz
    Eigen::Vector3d moment = Eigen::Vector3d::Zero();
    double bimoment = 0.0; // B = -E Iw psi'
};
// Feature 008d (T24b, design 008d §5.8): the forces of a state of the exact
// bar as the second order feeds them back, spatial (the rod about the
// undeformed bar): the force states as they are, the moment states m_e plus
// P(M0) theta (their shift in the engine, ADR 0008 addenda); T about the
// shear centre. `reference` is the state the bar was solved with.
[[nodiscard]] ReferencePoint spatialForces(const BeamData& beam, const BarState& state,
                                           const ReferencePoint& reference);

// Feature 008c: with `junctions`, the local dofs of the junctions between
// the parts of the engine (partStiffnesses) are given instead of solved
// for: the shape of a bar buckling with its ends held (design 008c §5.6).
[[nodiscard]] BarState stateAt(const BeamData& beam, double length, const SpanLoads& loads,
                               bool planar, const StateBarVector& ends, double s,
                               Side side = Side::After, std::span<const double> junctions = {});
// Feature 008d (T24b): the states at several positions, the parts and their
// junctions built once (`results` as long as `positions`).
void statesAt(const BeamData& beam, double length, const SpanLoads& loads, bool planar,
              const StateBarVector& ends, std::span<const double> positions, Side side,
              std::span<const double> junctions, std::span<BarState> results);

// Feature 008c (design 008c §5.4): the negative eigenvalues of a small
// symmetric matrix (its inertia), by cyclic Jacobi rotations, without
// allocating. Used for the Sturm count of the parts and the connections.
[[nodiscard]] int negativeEigenvalues(const StateBarMatrix& matrix);

// Feature 008c: the stiffness of each part of the engine, in order along
// the bar (the dofs of both ends of each part). Feature 008d: with the
// heights of `loads` (their load factor in the reference state).
[[nodiscard]] std::vector<StateBarMatrix> partStiffnesses(const BeamData& beam, double length,
                                                          bool planar, const SpanLoads& loads = {});

// Feature 008c (design 008c §5.6): the buckling mode of an exact bar with
// its nodes held, at the axial force of `beam` (a buckling factor where the
// internal dofs are singular): its flexible end dofs (zero where held by
// the nodes) and its junctions; nothing when it has no internal dofs.
struct ExactInternalMode
{
    StateBarVector ends;
    std::vector<double> junctions;
};
[[nodiscard]] std::optional<ExactInternalMode>
exactInternalMode(const BeamData& beam, ElementKind kind, const Eigen::Vector3d& x1,
                  const Eigen::Vector3d& x2, const SpanLoads& loads = {});

// REQ-008b-13, 008d-01, 03: the exact beam element (design 008b §5.3, 5.4)
// for a Line3 arc (no dofs at its middle node) and a Line2 with warping (or
// in the second order): the exact flexible length, then the connections
// (springs, releases, the warping of a non-continuous end condensed with
// its bimoment spring, a restrained one removed), the offsets and the
// rotation of each end.
class ExactBeamElement final : public ElementFormulation
{
public:
    // `beams` and `loads` are indexed by ElementIndex and must outlive the
    // formulation. Feature 008c: with `negativePivots` (indexed the same),
    // compute() writes the negative pivots of the element's internal
    // condensations, for the Sturm count (design 008c §5.4); each element
    // writes only its own entry. Feature 008d (design 008d §5.2):
    // `continuous` says which ends use the warping dof of their node; all
    // the beams of the formulation agree with BeamData::warpingContinuous.
    ExactBeamElement(ElementKind kind, std::span<const BeamData> beams,
                     std::span<const SpanLoads> loads, std::span<int> negativePivots = {},
                     std::array<bool, 2> continuous = {false, false});

    [[nodiscard]] DofMask dofsAt(ElementType type, int localNode) const override;
    [[nodiscard]] Expected<void> compute(const ElementNodes& nodes, ElementIndex element,
                                         Eigen::Ref<Eigen::MatrixXd> matrix,
                                         Eigen::Ref<Eigen::VectorXd> vector) const override;
    // REQ-032-04 to 07, 11 (design 032 §4.2): without the loads and without
    // the reference state.
    [[nodiscard]] Expected<void> mass(const ElementNodes& nodes, ElementIndex element,
                                      MassKind kind,
                                      Eigen::Ref<Eigen::MatrixXd> matrix) const override;

private:
    ElementKind m_kind;
    std::span<const BeamData> m_beams;
    std::span<const SpanLoads> m_loads;
    std::span<int> m_negativePivots;
    std::array<bool, 2> m_continuous;
};

// The flexible length of an exact beam: along the arc, or between the ends
// of the offsets.
[[nodiscard]] double exactLength(const BeamData& beam, const Eigen::Vector3d& x1,
                                 const Eigen::Vector3d& x2);

// REQ-008b-19: the local dofs of both ends of the exact flexible length
// (those of stateBarMatrices) from the values of the element's nodal dofs,
// in the element's order (the internal dofs of the connections recovered);
// with `endLoads`, also the forces the nodes apply on the flexible length.
[[nodiscard]] StateBarVector exactBeamEnds(const BeamData& beam, ElementKind kind,
                                           const SpanLoads& loads, const Eigen::Vector3d& x1,
                                           const Eigen::Vector3d& x2,
                                           std::span<const double> nodeValues,
                                           StateBarVector* endLoads = nullptr);

// The forces that the nodes apply on the exact flexible length, K d - f,
// from the local dofs of its ends.
[[nodiscard]] StateBarVector exactEndLoads(const BeamData& beam, double length,
                                           const SpanLoads& loads, bool planar,
                                           const StateBarVector& ends);

// REQ-008b-13: false when the connections let the exact flexible length
// move without strain.
[[nodiscard]] bool hasStableExactConnections(const BeamData& beam, ElementKind kind, double length);

} // namespace fem::core
