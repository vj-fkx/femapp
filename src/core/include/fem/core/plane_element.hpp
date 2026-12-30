#pragma once

#include <fem/core/element_formulation.hpp>
#include <fem/core/element_integration.hpp>
#include <fem/core/element_tensors.hpp>
#include <fem/core/plane.hpp>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace fem::core {

// REQ-024-11, 14 (ADR 0023): the axes of a traction or a spring on an edge:
// global x, y, or the outward normal n and the tangent t = z x n (the
// direction of a counterclockwise walk along the outer boundary).
enum class EdgeAxes : std::uint8_t { Global, NormalTangent };

// What one side of a 2D element carries (ADR 0023). Side k goes from vertex
// k to vertex k + 1 (mod the vertex count).
struct PlaneSide
{
    // Traction, force per area of the boundary surface, at the two ends of
    // the side (in the side's direction, vertex k first); zero for none.
    EdgeAxes tractionAxes = EdgeAxes::Global;
    Eigen::Vector2d tractionStart = Eigen::Vector2d::Zero();
    Eigen::Vector2d tractionEnd = Eigen::Vector2d::Zero();
    // Distributed spring, force per length of the side per displacement
    // (plane strain: per unit thickness; axisymmetric: per length of the
    // meridian, over the whole turn); zero for none.
    EdgeAxes springAxes = EdgeAxes::Global;
    Eigen::Vector2d springStiffness = Eigen::Vector2d::Zero();

    [[nodiscard]] bool loaded() const noexcept
    {
        return !tractionStart.isZero(0.0) || !tractionEnd.isZero(0.0);
    }
    [[nodiscard]] bool sprung() const noexcept { return !springStiffness.isZero(0.0); }
};

// What a 2D element needs, resolved from the model (design 024 §5.1).
struct PlaneData
{
    PlaneState state = PlaneState::PlaneStress;
    QuadFormulation quad = QuadFormulation::IncompatibleModes;
    double youngsModulus = 0.0;
    double poissonsRatio = 0.0;
    double thickness = 1.0;  // plane stress; 1 otherwise
    double density = 0.0;    // REQ-032-01: rho
    double freeStrain = 0.0; // alpha * dT (the thermal strain in every normal direction)
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    PlaneTensor initialStrain{}; // REQ-024-04: eps_x, eps_y, gamma_xy, eps_theta
    Eigen::Vector2d bodyForce = Eigen::Vector2d::Zero(); // rho * g (x, y), per volume
    std::array<PlaneSide, 4> sides{};
    bool hasSides = false; // any side loaded or sprung
    // REQ-028-03, 10: the rule of the stiffness of a quadratic element (the
    // linear ones ignore it).
    Integration integration = Integration::Full;
};

// REQ-024-01 to 04, 11, 14: the 2D elasticity element on Tri3 and Quad4,
// and (REQ-028-01, 03 to 06) on Tri6, Quad8 and Quad9, with u, v per node.
// The matrix includes the springs of its sides; the vector, the equivalent
// loads of the temperature, the initial strain, the body force and the
// tractions of its sides.
class PlaneElement final : public ElementFormulation
{
public:
    // `data` is indexed by ElementIndex and must outlive the formulation.
    explicit PlaneElement(std::span<const PlaneData> data);

    [[nodiscard]] DofMask dofsAt(ElementType type, int localNode) const override;
    [[nodiscard]] Expected<void> compute(const ElementNodes& nodes, ElementIndex element,
                                         Eigen::Ref<Eigen::MatrixXd> matrix,
                                         Eigen::Ref<Eigen::VectorXd> vector) const override;
    // REQ-032-01, 07: independent of the formulation, the integration and the loads.
    [[nodiscard]] Expected<void> mass(const ElementNodes& nodes, ElementIndex element,
                                      MassKind kind,
                                      Eigen::Ref<Eigen::MatrixXd> matrix) const override;

private:
    std::span<const PlaneData> m_data;
};

// REQ-024-05: the stresses and strains of one 2D element (design 024 §5.1)
// at all its nodes (Quad4: extrapolated from the 2 x 2 Gauss points; Tri3:
// the constant value) and at its centroid (the mean of the Gauss points),
// appended to `out` as one more element (ADR 0027). Recovers the
// incompatible modes of a QM6. `displacements` are u, v per node, in local
// order. On failure `out` is left unchanged.
[[nodiscard]] Expected<void> appendPlaneResult(const ElementNodes& nodes, const PlaneData& data,
                                               std::span<const Eigen::Vector2d> displacements,
                                               PlaneTensors& out);

// REQ-024-14: the forces of the springs of the element's sides on its nodes
// (K_s u, one per node in local order); zero without springs.
[[nodiscard]] std::vector<Eigen::Vector2d>
sideSpringForces(const ElementNodes& nodes, const PlaneData& data,
                 std::span<const Eigen::Vector2d> displacements);

} // namespace fem::core
