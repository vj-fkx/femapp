#pragma once

// Feature 038 (design §5.2, 5.3): the dense work of the direct solver.

#include <cstddef>
#include <cstdint>
#include <span>

namespace fem::core::detail {

// The sizes of the inner product block: rows by columns.
inline constexpr std::int64_t kKernelRows = 12;
inline constexpr std::int64_t kKernelColumns = 4;

// c -= a b^T on kKernelRows x kKernelColumns values: `a` holds `depth` groups
// of kKernelRows values, `b` of kKernelColumns; the columns of c are `stride`
// apart.
using Kernel = void (*)(std::int64_t depth, const double* a, const double* b, double* c,
                        std::int64_t stride);

void kernelPlain(std::int64_t depth, const double* a, const double* b, double* c,
                 std::int64_t stride);
#if defined(FEM_CORE_AVX2)
// Only where platform::hasAvx2Fma().
void kernelAvx2(std::int64_t depth, const double* a, const double* b, double* c,
                std::int64_t stride);
// y = A x on the block rows [begin, end) of a matrix in 3 x 3 blocks (see
// BlockMatrix, whose values have one more at the end); the second one with
// four vectors together.
void blockProductAvx2(const std::int64_t* rowStart, const std::int32_t* columns,
                      const double* values, const double* x, double* y, std::int64_t begin,
                      std::int64_t end);
void blockProduct4Avx2(const std::int64_t* rowStart, const std::int32_t* columns,
                       const double* values, const double* x, double* y, std::int64_t begin,
                       std::int64_t end);
#endif
// The fastest one this processor runs (REQ-038-03).
[[nodiscard]] Kernel bestKernel();

// A front of the multifrontal method: `columns` equations to eliminate, and
// `rows` below them. `factor` has columns + rows rows; `rest` is the square of
// the rows below. Only the lower triangles are used.
struct Front
{
    std::int64_t columns = 0;
    std::int64_t rows = 0;
    double* factor = nullptr; // (columns + rows) x columns, by columns
    double* rest = nullptr;   // rows x rows, by columns
};

// Whether to go on, asked between blocks (REQ-038-12).
class Watch
{
public:
    Watch() = default;
    virtual ~Watch() = default;
    Watch(const Watch&) = delete;
    Watch& operator=(const Watch&) = delete;
    Watch(Watch&&) = delete;
    Watch& operator=(Watch&&) = delete;
    [[nodiscard]] virtual bool stopped() = 0;
};

// L D L^T of the columns of the front, without pivoting: the unit lower
// triangle and the rows below overwrite `factor`, D goes to `pivots`, and
// `rest` loses L D L^T of the rows below. A pivot that is zero or not a number
// is kept as zero, with a column of zeros in L, so that the ones after it can
// be read. The split of the work does not depend on the threads: neither does
// the result.
void factorizeFront(const Front& front, std::span<double> pivots, Kernel kernel,
                    Watch* watch = nullptr);

// The operations (an addition and a product each) of factorizeFront().
[[nodiscard]] double frontOperations(std::int64_t columns, std::int64_t rows);

} // namespace fem::core::detail
