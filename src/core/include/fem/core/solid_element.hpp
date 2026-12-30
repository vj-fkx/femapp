#pragma once

#include <fem/core/element_formulation.hpp>
#include <fem/core/element_integration.hpp>
#include <fem/core/element_tensors.hpp>
#include <fem/core/solid.hpp>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace fem::core {

// REQ-025-13: the axes of a spring on a face: global x, y, z, or the outward
// normal (x of the stiffness) and the tangential plane (y, for both
// tangential directions).
enum class FaceAxes : std::uint8_t { Global, NormalTangent };

// What one face of a 3D element carries (design 025 §5.1, as ADR 0023).
// Faces are numbered as in elementFaces(family) (mesh_surface.hpp).
struct SolidFace
{
    Eigen::Vector3d traction = Eigen::Vector3d::Zero(); // global, force per area
    double pressure = 0.0;                              // force per area, positive inward
    FaceAxes springAxes = FaceAxes::Global;
    Eigen::Vector3d spring = Eigen::Vector3d::Zero(); // force per area per displacement

    [[nodiscard]] bool loaded() const noexcept { return !traction.isZero(0.0) || pressure != 0.0; }
    [[nodiscard]] bool sprung() const noexcept { return !spring.isZero(0.0); }
};

// What a 3D element needs, resolved from the model (design 025 §5.1).
struct SolidData
{
    HexFormulation hex = HexFormulation::IncompatibleModes;
    double youngsModulus = 0.0;
    double poissonsRatio = 0.0;
    double density = 0.0;    // REQ-032-02: rho
    double freeStrain = 0.0; // alpha * dT, in every normal direction
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    SolidTensor initialStrain{};                         // REQ-025-04
    Eigen::Vector3d bodyForce = Eigen::Vector3d::Zero(); // rho * g, per volume
    std::array<SolidFace, 6> faces{};
    bool hasFaces = false; // any face loaded or sprung
    // REQ-028-03, 10: the rule of the stiffness of a quadratic element (the
    // linear ones ignore it).
    Integration integration = Integration::Full;
};

// REQ-025-01 to 05, 11, 13: the 3D elasticity element on Tet4, Wedge6,
// Pyramid5 and Hex8, and (REQ-028-02 to 06) on Tet10, Hex20, Hex27,
// Wedge15, Wedge18 and Pyramid13 (REQ-029-12: and Pyramid14), with u, v, w
// per node. The matrix includes the springs of its faces; the vector, the
// equivalent loads of the temperature, the initial strain, the body force
// and the loads of its faces. A Jacobian determinant <= 0 at an integration point is an error
// naming the element.
class SolidElement final : public ElementFormulation
{
public:
    // `data` is indexed by ElementIndex and must outlive the formulation.
    explicit SolidElement(std::span<const SolidData> data);

    [[nodiscard]] DofMask dofsAt(ElementType type, int localNode) const override;
    [[nodiscard]] Expected<void> compute(const ElementNodes& nodes, ElementIndex element,
                                         Eigen::Ref<Eigen::MatrixXd> matrix,
                                         Eigen::Ref<Eigen::VectorXd> vector) const override;
    // REQ-032-02, 07: independent of the formulation, the integration and the loads.
    [[nodiscard]] Expected<void> mass(const ElementNodes& nodes, ElementIndex element,
                                      MassKind kind,
                                      Eigen::Ref<Eigen::MatrixXd> matrix) const override;

private:
    std::span<const SolidData> m_data;
};

// REQ-025-21: the stresses and strains of one 3D element at all its nodes
// (extrapolated from the integration points; design 025 §5.1) and at its
// centroid (the mean of the points), appended to `out` as one more element
// (ADR 0027). Recovers the incompatible modes of a Hex8. `displacements`
// are per node, in local order. On failure `out` is left unchanged.
[[nodiscard]] Expected<void> appendSolidResult(const ElementNodes& nodes, const SolidData& data,
                                               std::span<const Eigen::Vector3d> displacements,
                                               SolidTensors& out);

// REQ-025-13: the forces of the springs of the element's faces on its nodes
// (K_s u, one per node in local order); zero without springs.
[[nodiscard]] std::vector<Eigen::Vector3d>
faceSpringForces(const ElementNodes& nodes, const SolidData& data,
                 std::span<const Eigen::Vector3d> displacements);

} // namespace fem::core
