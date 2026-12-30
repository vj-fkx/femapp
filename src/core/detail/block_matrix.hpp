#pragma once

// Feature 038 (design §5.4, 5.6): the matrix of the iterative solver, in 3 x 3
// blocks, and its preconditioner: the inverse of each block of the diagonal,
// and a coarse space with the rigid motions of groups of nodes.

#include <fem/core/assembler.hpp>
#include <fem/core/iterative_solver.hpp>
#include <fem/core/run_control.hpp>

#include <Eigen/Core>
#include <cstdint>
#include <optional>
#include <vector>

namespace fem::core::detail {

// Rows and columns are blocks of three places; the places without an equation
// have a unit diagonal. `Lanes` vectors at once, their values together at
// each place.
struct BlockMatrix
{
    std::int32_t blocks = 0;
    std::vector<std::int64_t> rowStart; // per block row
    std::vector<std::int32_t> columns;  // block column
    std::vector<double> values;         // 9 per block, by columns, and one more
    std::vector<double> inverse;        // 9 per block of the diagonal, by columns
    double largestDiagonal = 0.0;

    // The place in the matrix with a diagonal that is not positive, if any.
    // After a cancel (REQ-038-12) it returns early, with nothing of use.
    [[nodiscard]] std::optional<std::int32_t> build(const SparseMatrix& lower,
                                                    const std::vector<std::int32_t>& place,
                                                    std::int32_t blockCount,
                                                    const RunControl& control);
    // The lower triangle back again, without the places that have no equation.
    [[nodiscard]] SparseMatrix lower(const std::vector<std::int32_t>& place,
                                     const std::vector<std::int32_t>& equationAt) const;
    // y = A x on the block rows [begin, end).
    template <int Lanes>
    void times(const double* x, double* y, std::int64_t begin, std::int64_t end) const;
    // z = D^-1 r on the block rows [begin, end).
    template <int Lanes>
    void precondition(const double* r, double* z, std::int64_t begin, std::int64_t end) const;
};

// z += P (P^T A P)^-1 P^T r, with P the rigid motions of groups of blocks that
// are near each other: what the blocks of the diagonal cannot see.
struct CoarseSpace
{
    static constexpr int kMotions = 6;
    std::int32_t groups = 0;
    std::vector<std::int32_t> groupStart; // into members
    std::vector<std::int32_t> members;    // blocks
    std::vector<std::int32_t> groupOf;    // per block; -1: none
    // Per block: its place about the middle of the group, over the size of
    // it, and 1 for each component with an equation.
    std::vector<Eigen::Vector3d> arm;
    std::vector<Eigen::Vector3d> free;
    std::vector<std::uint8_t> turns; // per group: whether it has the rotations
    Eigen::MatrixXd inverse;         // full

    // Without groups when the model is small or has no points, and after a
    // cancel.
    void build(const BlockMatrix& matrix, const BlockLayout& layout,
               const std::vector<std::int32_t>& place, const RunControl& control);
    [[nodiscard]] bool empty() const { return groups == 0; }
    template <int Lanes>
    void add(const double* r, double* z) const;
};

} // namespace fem::core::detail
