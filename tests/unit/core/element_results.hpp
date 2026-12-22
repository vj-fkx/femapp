#pragma once

// The result of one 2D or 3D element as a small value (the shape of the
// PlaneResult and SolidResult before ADR 0027), from appendPlaneResult and
// appendSolidResult: for the element tests, which look at one element.

#include <fem/core/expected.hpp>
#include <fem/core/plane_element.hpp>
#include <fem/core/solid_element.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <span>
#include <vector>

namespace fem::test {

template <class Tensor>
struct OneElementResult
{
    std::uint8_t corners = 0; // the nodes of the element with values
    std::vector<Tensor> stress;
    std::vector<Tensor> strain;
    Tensor centroidStress{};
};

template <class Tensor>
OneElementResult<Tensor> oneElementOf(const core::ElementTensors<Tensor>& table)
{
    OneElementResult<Tensor> result;
    result.corners = static_cast<std::uint8_t>(table.count(0));
    result.stress.assign(table.stress.begin(), table.stress.end());
    result.strain.assign(table.strain.begin(), table.strain.end());
    result.centroidStress = table.centroidOf(0);
    return result;
}

inline core::Expected<OneElementResult<core::PlaneTensor>>
planeResultOf(const core::ElementNodes& nodes, const core::PlaneData& data,
              std::span<const Eigen::Vector2d> displacements)
{
    core::PlaneTensors table;
    if (auto ok = core::appendPlaneResult(nodes, data, displacements, table); !ok) {
        return tl::unexpected(ok.error());
    }
    return oneElementOf(table);
}

inline core::Expected<OneElementResult<core::SolidTensor>>
solidResultOf(const core::ElementNodes& nodes, const core::SolidData& data,
              std::span<const Eigen::Vector3d> displacements)
{
    core::SolidTensors table;
    if (auto ok = core::appendSolidResult(nodes, data, displacements, table); !ok) {
        return tl::unexpected(ok.error());
    }
    return oneElementOf(table);
}

} // namespace fem::test
