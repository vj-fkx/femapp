#pragma once

// Feature 032: the mass of a model. The matrix itself is assembled with
// assembleMass() (assembler.hpp).

#include <fem/core/expected.hpp>
#include <fem/core/model.hpp>

#include <Eigen/Core>

namespace fem::core {

// REQ-032-10: per unit thickness in plane strain, over the whole turn in an
// axisymmetric model (whose centre is on the axis). With the nodal masses
// (REQ-033-09).
struct MassSummary
{
    double mass = 0.0;
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
};

// Fails with the issues of the model, as the analyses, and without a density
// or without any mass (REQ-032-09).
[[nodiscard]] Expected<MassSummary> massSummary(const Model& model, int threads = 0);

} // namespace fem::core
