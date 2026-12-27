#include "detail/static_stages.hpp"

#include <fem/core/assembler.hpp>
#include <fem/core/mass_matrix.hpp>

#include <algorithm>
#include <memory>
#include <vector>

namespace fem::core {

// NOLINTBEGIN(performance-unnecessary-value-param): the Ref of the interface.
Expected<void> ElementFormulation::mass(const ElementNodes& /*nodes*/, ElementIndex /*element*/,
                                        MassKind /*kind*/,
                                        Eigen::Ref<Eigen::MatrixXd> /*matrix*/) const
{
    return makeError("This element has no mass matrix.");
}
// NOLINTEND(performance-unnecessary-value-param)

Expected<MassSummary> massSummary(const Model& model, int threads)
{
    const StaticOptions options{.threads = threads};
    const auto problem = detail::StaticProblem::prepare(model, options, false);
    if (!problem) {
        return tl::unexpected(problem.error());
    }
    if (auto checked = (*problem)->checkMass(); !checked) {
        return tl::unexpected(checked.error());
    }
    // A foundation bends the field of the beams, so that a translation is no
    // rigid motion of the matrix. The mass depends on neither the foundations
    // nor the releases (which may need them to be stable): without both.
    Model bare;
    auto plain = problem->get();
    Expected<std::unique_ptr<detail::StaticProblem>> bareProblem;
    if (!model.foundations.empty()) {
        bare = model;
        bare.foundations.clear();
        bare.endConnections.clear();
        bareProblem = detail::StaticProblem::prepare(bare, options, false);
        if (!bareProblem) {
            return tl::unexpected(bareProblem.error());
        }
        plain = bareProblem->get();
    }
    const auto moments = massMoments(plain->mesh(), plain->dofs(), plain->sets(), threads);
    if (!moments) {
        return tl::unexpected(moments.error());
    }
    double mass = moments->mass;
    Eigen::Vector3d first = moments->first;
    for (const NodalMass& item : model.nodalMasses) { // REQ-033-09
        for (const NodeIndex node :
             resolve(plain->mesh(), item.nodes).value_or(std::vector<NodeIndex>{})) {
            mass += item.mass;
            first += item.mass * plain->mesh().nodeCoordinates(node);
        }
    }
    MassSummary summary{.mass = mass, .centre = first / mass};
    if (std::ranges::any_of(model.planeAssignments, [](const PlaneAssignment& plane) {
            return plane.state == PlaneState::Axisymmetric;
        })) {
        summary.centre.x() = 0.0;
    }
    return summary;
}

} // namespace fem::core
