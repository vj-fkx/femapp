#pragma once

// Feature 032 (design §4.1): the mass of the 2D and 3D elasticity elements,
// linear and quadratic, as pure functions of the element's nodes and its
// data. The messages do not name the element, the assembler does.

#include <fem/core/element_formulation.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/isoparametric.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/solid_element.hpp>

#include <Eigen/Core>

namespace fem::core::detail {

// REQ-032-01, 07: the mass of a 2D element (u, v per node), written over the
// zeroed `matrix`: the same scalar block in each direction. Consistent:
// integral of rho N^T N with massRule(). Lumped: the diagonal of the
// consistent mass scaled to keep the mass of the element (HRZ). Times the
// thickness in plane stress, 2 pi r in the axisymmetric state. Either
// orientation of the nodes is accepted.
[[nodiscard]] Expected<void> planeMass(const ElementNodes& nodes, const PlaneData& data,
                                       MassKind kind, Eigen::Ref<Eigen::MatrixXd>& matrix);

// REQ-032-02, 07: the same for a 3D element (u, v, w per node), whatever
// its formulation and its integration.
[[nodiscard]] Expected<void> solidMass(const ElementNodes& nodes, const SolidData& data,
                                       MassKind kind, Eigen::Ref<Eigen::MatrixXd>& matrix);

} // namespace fem::core::detail
