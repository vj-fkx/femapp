#include "detail/fallback_solver.hpp"

#include <utility>

namespace fem::core::detail {

FallbackSolver::FallbackSolver(IterativeOptions options, bool mayChange)
    : m_options(std::move(options))
    , m_mayChange(mayChange)
    , m_iterative(std::make_unique<IterativeSolver>(m_options))
{}

Expected<void> FallbackSolver::factorize(const SparseMatrix& lowerTriangle)
{
    m_direct.reset();
    return m_iterative->factorize(lowerTriangle);
}

Expected<Eigen::VectorXd> FallbackSolver::solve(const Eigen::VectorXd& rhs) const
{
    auto solution = solveMany(rhs);
    if (!solution) {
        return tl::unexpected(solution.error());
    }
    return Eigen::VectorXd(solution->col(0));
}

Expected<Eigen::MatrixXd> FallbackSolver::solveMany(const Eigen::MatrixXd& rhs) const
{
    if (!m_direct) {
        auto solution = m_iterative->solveMany(rhs);
        if (solution || !m_mayChange || solution.error().cancelled ||
            m_iterative->suspectIsMechanism()) {
            return solution;
        }
        auto direct = std::make_unique<SparseCholesky>(
            DirectOptions{.threads = m_options.threads,
                          .control = {.cancel = m_options.control.cancel, .progress = {}}});
        if (auto ready = direct->factorize(m_iterative->matrix()); !ready) {
            return ready.error().cancelled
                       ? tl::unexpected(ready.error())
                       : tl::unexpected(Error{.message = solution.error().message + " " +
                                                         ready.error().message});
        }
        m_direct = std::move(direct);
    }
    return m_direct->solveMany(rhs);
}

} // namespace fem::core::detail
