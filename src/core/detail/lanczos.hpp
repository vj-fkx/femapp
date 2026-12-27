#pragma once

// Feature 033 (design 033 §4.2, ADR 0031): the smallest eigenvalues of
// K x = lambda M x by a shift-invert block Lanczos over the LinearSolver
// interface.

#include <fem/core/assembler.hpp>
#include <fem/core/expected.hpp>
#include <fem/core/linear_solver.hpp>
#include <fem/core/run_control.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <optional>
#include <random>

namespace fem::core::detail {

struct LanczosOptions
{
    int count = 10;          // the eigenpairs wanted
    int block = 4;           // vectors per step
    double tolerance = 1e-8; // of ||A x - theta x|| / theta in the norm of M
    int maxSteps = 0;        // 0: automatic
    // REQ-033-10: Solution, with the step and the fraction converged; checked
    // before every solution. The solver has its own copy to stop inside one.
    RunControl control{};
};

struct EigenPairs
{
    Eigen::VectorXd values;  // lambda, ascending
    Eigen::MatrixXd vectors; // columns, M-orthonormal
};

// A = (K - shift M)^-1 M is symmetric in the inner product of M, with the
// eigenvalues theta = 1 / (lambda - shift): the largest are the smallest
// lambda above the shift. M is symmetric positive semidefinite, given by its
// lower triangle; `solver` holds the factorization of K - shift M, which must
// be positive definite. The basis is kept M-orthonormal by full (repeated)
// orthogonalization; the start vectors pass through A, so that nothing of the
// null space of M enters; the basis restarts with its best Ritz vectors
// (thick restart). The random vectors come from a fixed seed.
class BlockLanczos
{
public:
    BlockLanczos(const SparseMatrix& mass, const LinearSolver& solver, double shift,
                 LanczosOptions options);

    // Steps until the wanted pairs converge, or as many as there are. May be
    // called again after deflate(), to confirm or to find what was missed.
    [[nodiscard]] Expected<void> run();
    // Keeps the converged pairs only and starts again from random vectors
    // M-orthogonal to them: a repeated eigenvalue with more copies than the
    // block may hide from the first sequence.
    void deflate();

    // The pairs of the last run(), at most `count`; fewer when the problem
    // has no more finite eigenvalues.
    [[nodiscard]] EigenPairs pairs() const;
    // The estimate (from above) of the eigenvalue after `index` pairs, if any.
    [[nodiscard]] std::optional<double> estimate(int index) const;
    // Whether every finite eigenvalue is in the basis.
    [[nodiscard]] bool exhausted() const { return m_exhausted && m_pending == 0; }
    [[nodiscard]] int solves() const { return m_solves; }
    [[nodiscard]] int restarts() const { return m_restarts; }

private:
    // One block: A applied to the pending vectors, which join the basis.
    [[nodiscard]] Expected<void> step();
    // Adds random vectors to the pending block until it has `block`.
    [[nodiscard]] Expected<void> fill();
    [[nodiscard]] Expected<Eigen::MatrixXd> apply(const Eigen::MatrixXd& x);
    // Orthogonalizes w against the first `columns` vectors, adding the
    // coefficients to `h`; returns its norm afterwards.
    double orthogonalize(Eigen::VectorXd& w, Eigen::Index columns, Eigen::VectorXd& h) const;
    void ritz();
    // The basis becomes the first `keep` Ritz vectors and the pending block.
    void compress(Eigen::Index keep);
    [[nodiscard]] double residual(Eigen::Index i) const;
    [[nodiscard]] Eigen::Index convergedCount() const;
    [[nodiscard]] double lambda(Eigen::Index i) const;

    const SparseMatrix& m_mass;
    const LinearSolver& m_solver;
    double m_shift;
    LanczosOptions m_options;
    Eigen::Index m_n;
    Eigen::Index m_capacity;
    std::mt19937_64 m_random;

    Eigen::MatrixXd m_basis;         // the vectors in the basis, then the pending block
    Eigen::Index m_size = 0;         // in the basis
    Eigen::Index m_pending = 0;      // orthonormal, not yet multiplied by A
    Eigen::MatrixXd m_projected;     // V^T M A V
    Eigen::MatrixXd m_coupling;      // pending x basis: Q^T M A V
    Eigen::VectorXd m_theta;         // of the basis, descending
    Eigen::MatrixXd m_ritz;          // their coordinates in the basis
    bool m_exhausted = false;        // random vectors add nothing more
    int m_minSteps = 0;              // before the next run() may stop
    int m_solves = 0;
    int m_restarts = 0;
    int m_steps = 0;
    double m_fraction = 0.0;
    // The first eigenvalue after the wanted ones must be known this well
    // (relative residual), so that a gap can be told.
    double m_nextTolerance = 1e-2;
};

} // namespace fem::core::detail
