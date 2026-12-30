#pragma once

#include <fem/core/assembler.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/run_control.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <optional>

namespace fem::core {

// REQ-006-15: a solver for symmetric positive definite sparse systems, given
// by their lower triangle. Other solvers (iterative, external) plug in here.
class LinearSolver
{
public:
    LinearSolver() = default;
    virtual ~LinearSolver() = default;
    LinearSolver(const LinearSolver&) = delete;
    LinearSolver& operator=(const LinearSolver&) = delete;
    LinearSolver(LinearSolver&&) = delete;
    LinearSolver& operator=(LinearSolver&&) = delete;

    [[nodiscard]] virtual Expected<void> factorize(const SparseMatrix& lowerTriangle) = 0;
    [[nodiscard]] virtual Expected<Eigen::VectorXd> solve(const Eigen::VectorXd& rhs) const = 0;
    // Feature 033: one solution per column of `rhs`; one after the other
    // unless a solver has something better.
    [[nodiscard]] virtual Expected<Eigen::MatrixXd> solveMany(const Eigen::MatrixXd& rhs) const;
};

struct DirectOptions
{
    int threads = 0;      // 0: all cores; the result does not depend on it
    RunControl control{}; // Factorization, with its fraction; cancel
    // REQ-038-09: what the factor may take, in bytes; 0: what is free.
    std::int64_t memory = 0;
};

// REQ-038-08, 09: what a factorization will take.
struct DirectEstimate
{
    std::int64_t entries = 0; // of the factor
    std::int64_t bytes = 0;
    double operations = 0.0; // an addition and a product each
};

// REQ-006-15, 16: sparse LDL^T (feature 038, ADR 0036: multifrontal, on all
// cores, by nested dissection). A zero,
// negative or negligible pivot (below 1e-14 of the largest) means a singular
// or indefinite matrix, such as a mechanism.
class SparseCholesky final : public LinearSolver
{
public:
    explicit SparseCholesky(DirectOptions options = {});
    ~SparseCholesky() override;
    SparseCholesky(const SparseCholesky&) = delete;
    SparseCholesky& operator=(const SparseCholesky&) = delete;
    SparseCholesky(SparseCholesky&&) = delete;
    SparseCholesky& operator=(SparseCholesky&&) = delete;

    [[nodiscard]] Expected<void> factorize(const SparseMatrix& lowerTriangle) override;
    [[nodiscard]] Expected<Eigen::VectorXd> solve(const Eigen::VectorXd& rhs) const override;

    [[nodiscard]] Expected<Eigen::MatrixXd> solveMany(const Eigen::MatrixXd& rhs) const override;

    // The order and the structure of the factor, kept for the next
    // factorizations of a matrix with the same pattern. factorize() and
    // factorizeIndefinite() do it themselves when needed, and fail, without
    // starting, when the factor does not fit in the memory available.
    [[nodiscard]] DirectEstimate analyze(const SparseMatrix& lowerTriangle);

    // Of the factor, once analyzed (REQ-038-11).
    [[nodiscard]] std::int64_t factorBytes() const;

    // REQ-007-15: after a failed factorize(), the first equation (in the
    // numbering of the input matrix) whose pivot was not clearly positive;
    // after a failed factorizeIndefinite(), the first negligible pivot.
    [[nodiscard]] std::optional<std::int32_t> singularEquation() const;

    // REQ-008c-08, 10 (ADR 0007): LDL^T of a symmetric matrix that may be
    // indefinite, without pivoting: it fails only on a negligible pivot
    // (below 1e-14 of the largest). The symbolic analysis is kept while the
    // pattern of the matrix stays the same.
    [[nodiscard]] Expected<void> factorizeIndefinite(const SparseMatrix& lowerTriangle);

    // The negative pivots of the last successful factorization: by
    // Sylvester's law, the number of negative eigenvalues of the matrix.
    [[nodiscard]] std::int64_t negativePivots() const;
    // The first negative pivot in elimination order, as an equation of the
    // input matrix: where the matrix stops being positive definite.
    [[nodiscard]] std::optional<std::int32_t> firstNegativeEquation() const;

    // Feature 033: the smallest pivot of the last successful
    // factorizeIndefinite(), in magnitude, against the diagonal entry of its
    // own equation: how near the matrix is to a singular one.
    struct WeakestPivot
    {
        double ratio = 1.0;
        std::int32_t equation = -1;
    };
    [[nodiscard]] WeakestPivot weakestPivot() const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace fem::core
