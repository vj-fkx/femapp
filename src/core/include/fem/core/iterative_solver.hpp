#pragma once

#include <fem/core/linear_solver.hpp>
#include <fem/core/run_control.hpp>
#include <fem/core/sparse_accelerator.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace fem::core {

// Feature 038: where each equation goes in the 3 x 3 blocks: the translations
// of a node in one block, its rotations in another.
struct BlockLayout
{
    std::vector<std::int32_t> place; // per equation: 3 block + component
    std::int32_t blocks = 0;
    // Per block of translations, its node; not finite for the others. Without
    // points there is no coarse space (design 038 §5.6).
    std::vector<Eigen::Vector3d> points;
};

// REQ-025-16 (ADR 0024): options of the preconditioned conjugate gradients.
struct IterativeOptions
{
    double tolerance = 1e-8; // ||r|| / ||b||
    int maxIterations = 0;   // 0: automatic (design 025 §5.2)
    int threads = 0;         // 0: all cores
    RunControl control{};    // REQ-025-18: Solution, iteration, residual; cancel
    BlockLayout layout{};    // empty: consecutive equations
    // REQ-038-04: solves there when it can, and on the processor otherwise.
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::shared_ptr<SparseAccelerator> accelerator{};
};

struct IterativeReport
{
    int iterations = 0;
    double residual = 0.0; // relative, at the end
    bool converged = false;
    // NOLINTBEGIN(readability-redundant-member-init): GCC warns without the {}
    std::string device{};   // REQ-038-11: the accelerator that solved it, or empty
    std::string fallback{}; // REQ-038-06: why the accelerator did not
    // NOLINTEND(readability-redundant-member-init)
};

// REQ-025-16, 18, 19 (ADR 0024, 0037): conjugate gradients on the full matrix
// in 3 x 3 blocks, in parallel with TBB or on an accelerator, preconditioned by
// the inverted blocks of the diagonal and, for large models with points, by the
// rigid motions of groups of nodes. factorize() takes the lower triangle (as
// SparseCholesky). Without a layout, the equations fill the blocks in order,
// or one each with `blockSize` 1. solve() fails when cancelled, on a non-positive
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
    // Whether it failed there, and not for lack of convergence.
    [[nodiscard]] bool suspectIsMechanism() const noexcept;
    // The lower triangle given to factorize(), for another solver.
    [[nodiscard]] SparseMatrix matrix() const;
    // Whether the last failure was a cancellation.
    [[nodiscard]] bool cancelled() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace fem::core
