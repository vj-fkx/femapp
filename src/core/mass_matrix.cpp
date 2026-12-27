#include "detail/static_stages.hpp"

#include <fem/core/assembler.hpp>
#include <fem/core/mass_matrix.hpp>

#include <algorithm>

namespace fem::core {

Expected<void> ElementFormulation::mass(const ElementNodes& /*nodes*/, ElementIndex /*element*/,
                                        MassKind /*kind*/,
                                        Eigen::Ref<Eigen::MatrixXd> /*matrix*/) const
{
    return makeError("This element has no mass matrix.");
}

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
    const auto moments =
        massMoments((*problem)->mesh(), (*problem)->dofs(), (*problem)->sets(), threads);
    if (!moments) {
        return tl::unexpected(moments.error());
    }
    MassSummary summary{.mass = moments->mass, .centre = moments->first / moments->mass};
    if (std::ranges::any_of(model.planeAssignments, [](const PlaneAssignment& plane) {
            return plane.state == PlaneState::Axisymmetric;
        })) {
        summary.centre.x() = 0.0;
    }
    return summary;
}

} // namespace fem::core
