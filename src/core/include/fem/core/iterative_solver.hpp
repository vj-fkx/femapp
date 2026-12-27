#pragma once

#include <fem/core/linear_solver.hpp>
#include <fem/core/run_control.hpp>

#include <cstdint>
#include <memory>
#include <optional>

namespace fem::core {

// REQ-025-16 (ADR 0024): options of the preconditioned conjugate gradients.
struct IterativeOptions
{
    double tolerance = 1e-8; // ||r|| / ||b||
    int maxIterations = 0;   // 0: automatic (design 025 §5.2)
    int threads = 0;         // 0: all cores
    RunControl control{};    // REQ-025-18: Solution, iteration, residual; cancel
};

struct IterativeReport
{
    int iterations = 0;
    double residual = 0.0; // relative, at the end
    bool converged = false;
};

// REQ-025-16, 18, 19 (ADR 0024): conjugate gradients with a nodal block
// Jacobi preconditioner on the full matrix in rows, in parallel with TBB.
// factorize() takes the lower triangle (as SparseCholesky) and builds the
// rows and the inverted diagonal blocks of `blockSize` dofs (the dofs of a
// node are consecutive). solve() fails when cancelled, on a non-positive
// curvature (an indefinite matrix: a mechanism), or without convergence.
class IterativeSolver final : public LinearSolver
{
public:
    explicit IterativeSolver(IterativeOptions options = {}, int blockSize = 3);
    ~IterativeSolver() override;
    IterativeSolver(const IterativeSolver&) = delete;
    IterativeSolver& operator=(const IterativeSolver&) = delete;
    IterativeSolver(IterativeSolver&&) = delete;
    IterativeSolver& operator=(IterativeSolver&&) = delete;

    [[nodiscard]] Expected<void> factorize(const SparseMatrix& lowerTriangle) override;
    [[nodiscard]] Expected<Eigen::VectorXd> solve(const Eigen::VectorXd& rhs) const override;

    // Feature 033: the columns in groups of up to four, each with its own
    // conjugate gradients but sharing the products with the matrix, which
    // are mostly memory traffic; the results do not depend on the threads.
    // report() then has the most iterations and the largest residual.
    [[nodiscard]] Expected<Eigen::MatrixXd> solveMany(const Eigen::MatrixXd& rhs) const override;

    // The last solve.
    [[nodiscard]] const IterativeReport& report() const noexcept;
    // After an indefinite failure: the equation with the largest component
    // of the search direction (the probable place of a mechanism).
    [[nodiscard]] std::optional<std::int32_t> suspectEquation() const noexcept;
    // Whether the last failure was a cancellation.
    [[nodiscard]] bool cancelled() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace fem::core
