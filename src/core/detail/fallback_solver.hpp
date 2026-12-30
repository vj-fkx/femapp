#pragma once

// REQ-038-07: the iterative solver, and the direct one from the moment it does
// not converge.

#include <fem/core/iterative_solver.hpp>
#include <fem/core/linear_solver.hpp>

#include <memory>

namespace fem::core::detail {

class FallbackSolver final : public LinearSolver
{
public:
    // Without `mayChange`, only the iterative one: it was asked for.
    FallbackSolver(IterativeOptions options, bool mayChange);

    [[nodiscard]] Expected<void> factorize(const SparseMatrix& lowerTriangle) override;
    [[nodiscard]] Expected<Eigen::VectorXd> solve(const Eigen::VectorXd& rhs) const override;
    [[nodiscard]] Expected<Eigen::MatrixXd> solveMany(const Eigen::MatrixXd& rhs) const override;

    [[nodiscard]] const IterativeSolver& iterative() const { return *m_iterative; }
    // The direct solver, once it was needed.
    [[nodiscard]] const SparseCholesky* direct() const { return m_direct.get(); }

private:
    IterativeOptions m_options;
    bool m_mayChange;
    std::unique_ptr<IterativeSolver> m_iterative;
    mutable std::unique_ptr<SparseCholesky> m_direct;
};

} // namespace fem::core::detail
