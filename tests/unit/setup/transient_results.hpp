#pragma once

// Feature 034: transient results made by hand for the tests of the app: each
// instant the static result of the loads times a factor.

#include "frame_document.hpp"

#include <fem/core/static_analysis.hpp>
#include <fem/core/transient_analysis.hpp>
#include <fem/setup/analysis.hpp>
#include <fem/setup/build.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

namespace fem::setup::test {

// The velocities and accelerations of the instants: these times the
// displacements.
inline constexpr double kVelocityFactor = 10.0;
inline constexpr double kAccelerationFactor = -100.0;

inline c::TransientFrame frameOf(c::StaticResult state, double time)
{
    c::TransientFrame frame;
    frame.time = time;
    frame.state = std::move(state);
    for (const Eigen::Vector3d& u : frame.state.displacements) {
        frame.velocities.emplace_back(kVelocityFactor * u);
        frame.accelerations.emplace_back(kAccelerationFactor * u);
    }
    return frame;
}

// The largest component of the displacements of the instants.
inline c::TransientPeak peakOf(const std::vector<c::TransientFrame>& frames)
{
    c::TransientPeak peak;
    for (const c::TransientFrame& frame : frames) {
        for (std::size_t n = 0; n < frame.state.displacements.size(); ++n) {
            for (int k = 0; k < 3; ++k) {
                const double u = frame.state.displacements[n][k];
                if (peak.node < 0 || std::abs(u) > std::abs(peak.value)) {
                    peak = {.value = u,
                            .node = static_cast<c::NodeIndex>(n),
                            .direction = k,
                            .time = frame.time};
                }
            }
        }
    }
    return peak;
}

// The case of a document with its forces times each factor, an instant each,
// `step` seconds apart.
inline s::AnalysisResult transientOf(const s::Document& document, const Drawing& drawing,
                                     const s::MeshContext& mesh, s::ItemId item,
                                     const std::vector<double>& factors, double step = 0.1)
{
    auto linear = s::runCase(document, drawing, mesh, item, {}).result;
    if (!linear) {
        throw std::logic_error("the case is not analysed");
    }
    const c::Model model = s::buildModel(document, drawing, mesh, {.item = item}).model;
    c::TransientResult transient;
    for (std::size_t k = 0; k < factors.size(); ++k) {
        c::Model scaled = model;
        for (c::NodalForce& load : scaled.nodalForces) {
            load.force *= factors[k];
            load.moment *= factors[k];
        }
        for (c::DistributedLoad& load : scaled.distributedLoads) {
            load.startValue *= factors[k];
            load.endValue *= factors[k];
        }
        auto state = c::runLinearStatic(scaled);
        if (!state) {
            throw std::logic_error(state.error().message);
        }
        transient.frames.push_back(frameOf(std::move(*state), step * static_cast<double>(k)));
    }
    transient.peak = peakOf(transient.frames);
    transient.step = step;
    transient.steps = static_cast<std::int64_t>(factors.size()) - 1;
    linear->settings.type = s::AnalysisType::Transient;
    linear->data = std::move(transient);
    return std::move(*linear);
}

inline const c::TransientResult& transientIn(const s::AnalysisResult& result)
{
    return std::get<c::TransientResult>(result.data);
}

} // namespace fem::setup::test
