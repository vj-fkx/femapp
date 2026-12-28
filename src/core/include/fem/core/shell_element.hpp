#pragma once

#include <fem/core/element_formulation.hpp>
#include <fem/core/element_tensors.hpp>
#include <fem/core/shell.hpp>
#include <fem/core/solid_element.hpp>

#include <Eigen/Core>
#include <array>
#include <optional>
#include <span>
#include <vector>

namespace fem::core {

// REQ-035-04: what one side of a shell element carries, per length, uniform.
// Side k goes from vertex k to vertex k + 1 (mod the vertex count).
struct ShellEdge
{
    Eigen::Vector3d global = Eigen::Vector3d::Zero(); // force, global axes
    // Force in the axes of the side: x outward from the element in its plane,
    // y along the side, z along the shell's normal.
    Eigen::Vector3d local = Eigen::Vector3d::Zero();
    double moment = 0.0; // about the side's direction (vertex k to k + 1)

    [[nodiscard]] bool loaded() const noexcept
    {
        return !global.isZero(0.0) || !local.isZero(0.0) || moment != 0.0;
    }
};

// What a shell element needs, resolved from the model (design 035 §4).
struct ShellData
{
    double youngsModulus = 0.0;
    double poissonsRatio = 0.0;
    double thickness = 1.0;
    double density = 0.0;                                // rho
    double freeStrain = 0.0;                             // alpha * dT, uniform
    double freeCurvature = 0.0;                          // alpha * dT/dz along the normal
    Eigen::Vector3d bodyForce = Eigen::Vector3d::Zero(); // rho * g, per volume
    double pressure = 0.0;                               // per area, against the normal
    Eigen::Vector3d traction = Eigen::Vector3d::Zero();  // per area, global
    // REQ-035-05: force per area per displacement (NormalTangent: x along the
    // normal, y for both tangential directions).
    FaceAxes springAxes = FaceAxes::Global;
    Eigen::Vector3d spring = Eigen::Vector3d::Zero();
    std::array<ShellEdge, 4> edges{};
    bool hasEdges = false;                                   // any edge loaded
    std::optional<Eigen::Vector3d> reference = std::nullopt; // of the local x
    // The normal is that of the right-hand rule over the element's nodes,
    // or its opposite.
    bool flip = false;
};

// REQ-035-01, 02, 04, 05, 08 (ADR 0033): the shell element on Tri3 and
// Quad4, anywhere in space, with u, v, w, rx, ry, rz per node. The matrix
// includes the springs of its face; the vector, the equivalent loads of the
// temperature, the weight, the face and the edges. A degenerate or folded
// element is an error.
class ShellElement final : public ElementFormulation
{
public:
    // `data` is indexed by ElementIndex and must outlive the formulation.
    explicit ShellElement(std::span<const ShellData> data);

    [[nodiscard]] DofMask dofsAt(ElementType type, int localNode) const override;
    [[nodiscard]] Expected<void> compute(const ElementNodes& nodes, ElementIndex element,
                                         Eigen::Ref<Eigen::MatrixXd> matrix,
                                         Eigen::Ref<Eigen::VectorXd> vector) const override;
    [[nodiscard]] Expected<void> mass(const ElementNodes& nodes, ElementIndex element,
                                      MassKind kind,
                                      Eigen::Ref<Eigen::MatrixXd> matrix) const override;

private:
    std::span<const ShellData> m_data;
};

// u, v, w, rx, ry, rz of one node.
using ShellMotion = Eigen::Matrix<double, 6, 1>;

// REQ-035-09: the internal forces and the generalized strains of one shell
// element at its nodes and at its centroid, in its local axes, appended to
// `out` as one more element (ADR 0027); returns the axes at its centre. The
// thermal strains are part of the strains, not of the forces. On failure
// `out` is left unchanged.
[[nodiscard]] Expected<ShellFrame> appendShellResult(const ElementNodes& nodes,
                                                     const ShellData& data,
                                                     std::span<const ShellMotion> motions,
                                                     ShellTensors& out);

// REQ-035-05: the forces of the springs of the face on the element's nodes
// (K_s u, one per node in local order); zero without springs.
[[nodiscard]] std::vector<Eigen::Vector3d>
shellSpringForces(const ElementNodes& nodes, const ShellData& data,
                  std::span<const Eigen::Vector3d> displacements);

} // namespace fem::core
