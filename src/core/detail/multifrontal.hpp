#pragma once

// Feature 038 (design §5.2, ADR 0036): L D L^T of a sparse symmetric matrix by
// the multifrontal method, in parallel over the elimination tree and inside
// its large fronts. Without pivoting: the pivots tell the inertia and where the
// matrix is singular. The result does not depend on the number of threads.

#include "detail/dense_kernels.hpp"

#include <fem/core/assembler.hpp>
#include <fem/core/run_control.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <vector>

namespace fem::core::detail {

class Multifrontal
{
public:
    Multifrontal();
    ~Multifrontal();
    Multifrontal(const Multifrontal&) = delete;
    Multifrontal& operator=(const Multifrontal&) = delete;
    Multifrontal(Multifrontal&&) noexcept;
    Multifrontal& operator=(Multifrontal&&) noexcept;

    // The order and the structure of the factor of a matrix given by its lower
    // triangle, compressed. All of these run in the current TBB arena.
    void analyze(const SparseMatrix& lower);
    // Whether the last analysis is of a matrix with this pattern.
    [[nodiscard]] bool analyzed(const SparseMatrix& lower) const;

    // Of the last analysis.
    [[nodiscard]] std::int64_t factorEntries() const;
    [[nodiscard]] std::int64_t bytes() const; // the factor and the largest stack of fronts
    [[nodiscard]] double operations() const;

    // The values, of the pattern analysed. False when cancelled; the pivots,
    // of any sign, are the caller's to judge.
    [[nodiscard]] bool factorize(const SparseMatrix& lower, const RunControl& control,
                                 Kernel kernel = bestKernel());
    // In the order of elimination, and the equation of each.
    [[nodiscard]] const std::vector<double>& pivots() const;
    [[nodiscard]] const std::vector<std::int32_t>& order() const;

    // One solution per column.
    [[nodiscard]] Eigen::MatrixXd solve(const Eigen::MatrixXd& rhs) const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_impl;
};

} // namespace fem::core::detail
