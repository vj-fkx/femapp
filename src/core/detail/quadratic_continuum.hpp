#pragma once

// Feature 028 (design §5.1 to 5.3): the 2D and 3D elasticity elements of
// second order, as pure functions of the element's nodes and its data. The
// formulations (PlaneElement, SolidElement) dispatch here for the quadratic
// types; the messages do not name the element, the caller does.

#include <fem/core/element_integration.hpp>
#include <fem/core/element_type.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/isoparametric.hpp>
#include <fem/core/plane.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/shape_functions.hpp>
#include <fem/core/solid.hpp>
#include <fem/core/solid_element.hpp>

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace fem::core::detail {

// Tri6, Quad8 and Quad9.
[[nodiscard]] bool isQuadraticPlane(ElementType type) noexcept;
// Tet10, Hex20, Hex27, Wedge15, Wedge18, Pyramid13 and Pyramid14.
[[nodiscard]] bool isQuadraticSolid(ElementType type) noexcept;

// REQ-028-01, 03 to 06: adds the stiffness of a quadratic 2D element (u, v
// per node: 2 n x 2 n, top left of `matrix`), with the springs of its
// sides, and its load vector (top of `vector`): body force, temperature and
// initial strain (always with the full rule) and the tractions of its
// sides. Side k goes from vertex k to vertex k + 1 through its mid node (a
// Line3, 3 Gauss points). The stiffness uses integrationRule(type,
// integration, axisymmetric). Either orientation of the nodes is accepted.
[[nodiscard]] Expected<void> quadraticPlaneStiffness(const ElementNodes& nodes,
                                                     const PlaneData& data, Integration integration,
                                                     Eigen::Ref<Eigen::MatrixXd> matrix,
                                                     Eigen::Ref<Eigen::VectorXd> vector);

// REQ-028-02 to 06: the same for a quadratic 3D element (u, v, w per node:
// 3 n x 3 n), with the pressures, tractions and springs of its faces
// (faces as in quadraticFaces(type), integrated with a degree 4 rule).
[[nodiscard]] Expected<void> quadraticSolidStiffness(const ElementNodes& nodes,
                                                     const SolidData& data, Integration integration,
                                                     Eigen::Ref<Eigen::MatrixXd> matrix,
                                                     Eigen::Ref<Eigen::VectorXd> vector);

// REQ-028-18: the stresses and total strains of one element at every node
// (local order, `count` of them) and the stress at its centroid. Computed
// at recoveryRule(type).points and taken to the nodes by its toNodes and to
// the centre of the element by its toCentre. Independent of the
// integration.
template <class Tensor>
struct QuadraticTensors
{
    int count = 0;
    std::array<Tensor, kMaxNodes> stress{};
    std::array<Tensor, kMaxNodes> strain{};
    Tensor centroidStress{};
};
using QuadraticPlaneTensors = QuadraticTensors<PlaneTensor>;
using QuadraticSolidTensors = QuadraticTensors<SolidTensor>;

// `displacements`: u, v per node in local order (missing ones are zero).
// The out-of-plane components follow planeResult (plane strain: sigma_z
// from the constraint, eps_z = 0; plane stress: sigma_z = 0, eps_z free;
// axisymmetric: the hoop components).
[[nodiscard]] Expected<QuadraticPlaneTensors>
quadraticPlaneStresses(const ElementNodes& nodes, const PlaneData& data,
                       std::span<const Eigen::Vector2d> displacements);
[[nodiscard]] Expected<QuadraticSolidTensors>
quadraticSolidStresses(const ElementNodes& nodes, const SolidData& data,
                       std::span<const Eigen::Vector3d> displacements);

// REQ-028-06: the forces of the springs of the sides / faces on the nodes
// (K_s u, one per node in local order, nodes.count of them); zero without
// springs, empty for a type that is not quadratic.
[[nodiscard]] std::vector<Eigen::Vector2d>
quadraticSideSpringForces(const ElementNodes& nodes, const PlaneData& data,
                          std::span<const Eigen::Vector2d> displacements);
[[nodiscard]] std::vector<Eigen::Vector3d>
quadraticFaceSpringForces(const ElementNodes& nodes, const SolidData& data,
                          std::span<const Eigen::Vector3d> displacements);

// The local nodes of a face of a quadratic solid, in the order of its type
// (Tri6, Quad8 or Quad9: the vertices of elementFaces(family) face, then the
// mid nodes of its edges, vertex k to k + 1, then the centre of a Quad9).
struct QuadraticFace
{
    ElementType type = ElementType::Tri6;
    int count = 0;
    std::array<std::uint8_t, 9> nodes{};
};

// The faces of a quadratic solid type, numbered as elementFaces(family);
// empty for other types.
[[nodiscard]] std::span<const QuadraticFace> quadraticFaces(ElementType type);

} // namespace fem::core::detail
