#include "detail/static_stages.hpp"
#include "detail/vibration.hpp"

#include <fem/core/mass_matrix.hpp>
#include <fem/core/modal_analysis.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace fem::core {

namespace {

// The value by which a mode is divided (REQ-033-05), as for a buckling mode:
// the largest translation, or rotation when the translations are rounding.
double scaleOf(const detail::StaticProblem& problem, const Eigen::VectorXd& values)
{
    const DofMap& dofs = problem.dofs();
    const Mesh& mesh = problem.mesh();
    Eigen::Vector3d lowest = Eigen::Vector3d::Constant(1e300);
    Eigen::Vector3d highest = Eigen::Vector3d::Constant(-1e300);
    for (NodeIndex node = 0; node < mesh.nodeCount(); ++node) {
        lowest = lowest.cwiseMin(mesh.nodeCoordinates(node));
        highest = highest.cwiseMax(mesh.nodeCoordinates(node));
    }
    double translation = 0.0;
    double rotation = 0.0;
    for (DofIndex d = 0; d < dofs.size(); ++d) {
        const auto type = dofs.typeOf(d);
        if (type > DofType::RZ) {
            continue; // the warping follows the twist
        }
        double& top = type >= DofType::RX ? rotation : translation;
        if (std::abs(values[d]) > std::abs(top)) {
            top = values[d];
        }
    }
    const double size = (highest - lowest).norm();
    const double scale =
        std::abs(translation) > 1e-6 * std::abs(rotation) * size ? translation : rotation;
    return scale != 0.0 ? scale : 1.0;
}

Expected<ModalResult> modal(const Model& model, const ModalOptions& options)
{
    const RunControl& control = options.base.control;
    if (control.cancelled()) {
        return makeCancelled();
    }
    // Checks the model as given, its loads and densities too.
    const auto summary = massSummary(model, options.base.threads);
    if (!summary) {
        return tl::unexpected(summary.error());
    }
    ModalResult out;
    out.mass = summary->mass;
    out.centre = summary->centre;
    const Model bare = detail::unloaded(model);
    const auto prepared = detail::StaticProblem::prepare(bare, options.base, false);
    if (!prepared) {
        return tl::unexpected(prepared.error());
    }
    const detail::StaticProblem& problem = **prepared;
    out.roles = problem.roles();
    detail::Vibration v;
    {
        auto system = problem.assemble();
        if (!system) {
            return tl::unexpected(system.error());
        }
        v.stiffness = std::move(system->matrix);
    }
    auto mass = problem.assembleMass(options.mass);
    if (!mass) {
        return tl::unexpected(mass.error());
    }
    v.mass = std::move(*mass);
    (void)detail::holdEmptyDofs(v.stiffness, v.mass);

    const auto modes = detail::naturalModes(problem, v, options, out.note);
    if (!modes) {
        return tl::unexpected(modes.error());
    }
    out.rigidModes = modes->rigid;
    const detail::EigenPairs& pairs = modes->pairs;

    const auto inertia = problem.massTimes(options.mass, detail::translations(problem.dofs()));
    if (!inertia) {
        return tl::unexpected(inertia.error());
    }
    // The directions in which the model can translate as a whole.
    const auto moves = detail::translatesAlong(model, problem.dofs());

    for (Eigen::Index i = 0; i < pairs.values.size(); ++i) {
        const Eigen::VectorXd values = problem.valuesOf(pairs.vectors.col(i), false);
        const double scale = scaleOf(problem, values);
        auto shape = problem.recover(values / scale, false, true);
        if (!shape) {
            return tl::unexpected(shape.error());
        }
        VibrationMode mode{.frequency = detail::frequencyOf(pairs.values[i]),
                           .displacements = std::move(shape->displacements),
                           .rotations = std::move(shape->rotations),
                           .warping = std::move(shape->warping),
                           .beams = std::move(shape->beams)};
        for (int axis = 0; axis < 3; ++axis) {
            // Of the sign of the shape shown.
            const double gamma = moves.at(static_cast<std::size_t>(axis))
                                     ? std::copysign(1.0, scale) * values.dot(inertia->col(axis))
                                     : std::numeric_limits<double>::quiet_NaN();
            mode.participation[axis] = gamma;
            mode.effectiveMass[axis] = gamma * gamma;
        }
        out.modes.push_back(std::move(mode));
        control.report(
            {.stage = RunStage::Recovery,
             .fraction = static_cast<double>(i + 1) / static_cast<double>(pairs.values.size())});
    }
    if (const auto count = static_cast<int>(out.modes.size()); count < options.count) {
        detail::addNote(out.note, "The model has only " + std::to_string(count) + " of the " +
                                      std::to_string(options.count) +
                                      " natural frequencies asked.");
    }
    if (v.massless > 0) {
        detail::addNote(out.note, detail::masslessNote(v.massless));
    }
    return out;
}

} // namespace

Expected<ModalResult> runModal(const Model& model, const ModalOptions& options)
{
    if (options.count < 1 || options.count > kMaxFrequencies) {
        return makeError("The number of frequencies must be between 1 and " +
                         std::to_string(kMaxFrequencies) + ", not " +
                         std::to_string(options.count) + ".");
    }
    // NaN too.
    const bool sensible = options.tolerance > 0.0 && options.tolerance < 1.0;
    if (!sensible) {
        return makeError("The tolerance of the frequencies must be between 0 and 1.");
    }
    auto result = modal(model, options);
    // REQ-011-08: an error met after a cancellation is the cancellation.
    if (!result && options.base.control.cancelled()) {
        return makeCancelled();
    }
    return result;
}

} // namespace fem::core
