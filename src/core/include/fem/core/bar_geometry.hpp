#pragma once

// Feature 013 (design §4; REQ-013-07, 08): the bars of a model without an
// analysis, for drawing them with their sections: a BeamResult per beam
// with where it is (origin, axes, arc, isoparametric curve) and no
// displacements, so that the sampling of results (result_sampling.hpp)
// gives the stations and frames of the model.

#include <fem/core/beam_result.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/mesh.hpp>
#include <fem/core/model.hpp>
#include <fem/core/result_sampling.hpp>

#include <Eigen/Core>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fem::core {

struct ModelGeometry
{
    std::shared_ptr<const Mesh> mesh;
    std::vector<std::optional<BeamResult>> beams; // per element
    std::vector<double> axialForce;               // 0 for trusses, NaN otherwise
    std::vector<Eigen::Vector3d> zeros;           // per node
    std::vector<std::string> sections;            // per element: its section ("" for none)

    // Views into this geometry: it must outlive them.
    [[nodiscard]] ResultFields fields() const;
};

// The bars of `model` as its analysis places them. Elements that are not
// bars, or whose setup fails (an invalid assignment), are left out. Fails
// only without a mesh.
[[nodiscard]] Expected<ModelGeometry> geometryOf(const Model& model);

} // namespace fem::core
