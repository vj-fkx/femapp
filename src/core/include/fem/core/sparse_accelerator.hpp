#pragma once

#include <fem/core/expected.hpp>
#include <fem/core/run_control.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace fem::core {

// Feature 038 (ADR 0037): what the iterative solver gives to a device that
// multiplies faster than the processor, in single precision. The core knows
// no GPU: the render module has one. The solver corrects what comes back, and
// checks it in double precision (REQ-038-05).

// A symmetric matrix in 3 x 3 blocks, in slices of kSliceRows block rows: the
// k-th blocks of the rows of a slice are together, and shorter rows are filled
// up. The rows are filled up to whole slices.
struct SlicedMatrix
{
    static constexpr std::uint32_t kSliceRows = 64;
    static constexpr std::uint32_t kNone = 0xFFFFFFFFU; // the column of a filling
    std::uint32_t rows = 0;                             // blocks, a multiple of kSliceRows
    std::vector<std::uint32_t> sliceStart;              // in blocks; slices + 1
    std::vector<std::uint32_t> columns;
    // Of the group of kSliceRows blocks at `s`, the component c (by columns)
    // of the block of the row r at 9 s + c kSliceRows + r.
    std::vector<float> values;
    // The inverse of the blocks of the diagonal, laid out in the same way.
    std::vector<float> inverse;
    // The coarse space of the preconditioner, or no group: for each row its
    // group, its arm about the middle of the group and a mask of the
    // components with an equation (bits 0 to 2) and of the rotations (bit 3).
    std::uint32_t groups = 0;
    std::vector<std::uint32_t> groupStart; // groups + 1, into members
    std::vector<std::uint32_t> members;    // rows
    std::vector<std::uint32_t> groupOf;    // per row; kNone without one
    std::vector<float> arm;                // 4 per row: x, y, z, the mask as a number
    std::vector<float> coarseInverse;      // (6 groups)^2
};

inline constexpr int kMostLanes = 4;

// The matrix on the device, and the conjugate gradients there. All calls from
// one thread.
class AcceleratedMatrix
{
public:
    AcceleratedMatrix() = default;
    virtual ~AcceleratedMatrix() = default;
    AcceleratedMatrix(const AcceleratedMatrix&) = delete;
    AcceleratedMatrix& operator=(const AcceleratedMatrix&) = delete;
    AcceleratedMatrix(AcceleratedMatrix&&) = delete;
    AcceleratedMatrix& operator=(AcceleratedMatrix&&) = delete;

    // Forgets the solution and the direction; `lanes` systems at once, 1 or
    // kMostLanes, their values together at each place.
    [[nodiscard]] virtual Expected<void> start(int lanes) = 0;
    // A new residual, from outside; the direction stays.
    [[nodiscard]] virtual Expected<void> setResidual(std::span<const float> r) = 0;

    struct Progress
    {
        int iterations = 0; // done in this call
        std::array<double, kMostLanes> residual{};
        bool indefinite = false; // no positive curvature
    };
    // Some iterations, fewer than `most` when each lane is under its target:
    // a short batch, so that the caller can report and stop.
    [[nodiscard]] virtual Expected<Progress> iterate(const std::array<double, kMostLanes>& target,
                                                     int most) = 0;
    // The solution since the last call, which starts again from zero.
    [[nodiscard]] virtual Expected<void> takeSolution(std::span<float> x) = 0;
};

class SparseAccelerator
{
public:
    SparseAccelerator() = default;
    virtual ~SparseAccelerator() = default;
    SparseAccelerator(const SparseAccelerator&) = delete;
    SparseAccelerator& operator=(const SparseAccelerator&) = delete;
    SparseAccelerator(SparseAccelerator&&) = delete;
    SparseAccelerator& operator=(SparseAccelerator&&) = delete;

    // Copies the matrix to the device; fails, with the reason, without one or
    // without enough memory there. Used from the thread that calls it.
    // A cancel stops the copy (REQ-038-12).
    [[nodiscard]] virtual Expected<std::unique_ptr<AcceleratedMatrix>>
    load(const SlicedMatrix& matrix, const RunControl& control) = 0;
    // The device, once load() has worked: "NVIDIA GeForce RTX 2060".
    [[nodiscard]] virtual std::string name() const = 0;
};

} // namespace fem::core
