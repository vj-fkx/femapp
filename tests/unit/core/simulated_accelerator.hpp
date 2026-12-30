#pragma once

// Feature 038: a device for the tests of core::SparseAccelerator, which works
// on the processor in single precision and can fail in every way.

#include <fem/core/sparse_accelerator.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace fem::core::test {

struct DeviceFaults
{
    bool noDevice = false;
    int lostAfter = -1; // calls of iterate()
    bool wrong = false; // solutions with an error that no iteration takes away
    bool notNumbers = false;
    int batch = 10;
    // NOLINTNEXTLINE(readability-redundant-member-init): GCC warns without it
    std::function<void()> onIterate{};
};

class SimulatedMatrix final : public AcceleratedMatrix
{
public:
    SimulatedMatrix(SlicedMatrix matrix, DeviceFaults faults)
        : m_matrix(std::move(matrix))
        , m_faults(std::move(faults))
    {}

    Expected<void> start(int lanes) override
    {
        m_lanes = static_cast<std::size_t>(lanes);
        const std::size_t size = 3 * std::size_t{m_matrix.rows} * m_lanes;
        m_x.assign(size, 0.0F);
        m_p.assign(size, 0.0F);
        m_rz = {};
        return {};
    }
    Expected<void> setResidual(std::span<const float> r) override
    {
        m_r.assign(r.begin(), r.end());
        m_starting = true;
        return {};
    }
    Expected<Progress> iterate(const std::array<double, kMostLanes>& target, int most) override
    {
        if (m_faults.onIterate) {
            m_faults.onIterate();
        }
        if (m_faults.lostAfter >= 0 && m_calls++ >= m_faults.lostAfter) {
            return makeError("The GPU was lost.");
        }
        Progress progress;
        std::array<bool, kMostLanes> active{};
        const auto turn = [&] {
            const std::vector<float> z = precondition();
            for (std::size_t l = 0; l < m_lanes; ++l) {
                progress.residual.at(l) = std::sqrt(dot(m_r, m_r, l));
                active.at(l) = progress.residual.at(l) > target.at(l);
                if (active.at(l)) {
                    const double rz = dot(m_r, z, l);
                    const double beta = m_rz.at(l) > 0.0 ? rz / m_rz.at(l) : 0.0;
                    m_rz.at(l) = rz;
                    for (std::size_t i = l; i < m_p.size(); i += m_lanes) {
                        m_p[i] = z[i] + (static_cast<float>(beta) * m_p[i]);
                    }
                }
            }
        };
        if (m_starting) {
            turn();
            m_starting = false;
        }
        for (int k = 0; k < std::min(most, m_faults.batch); ++k) {
            const std::vector<float> q = times(m_p);
            bool any = false;
            for (std::size_t l = 0; l < m_lanes; ++l) {
                if (!active.at(l) && k == 0 && progress.residual.at(l) == 0.0) {
                    active.at(l) = std::sqrt(dot(m_r, m_r, l)) > target.at(l);
                }
                if (!active.at(l)) {
                    continue;
                }
                any = true;
                const double pq = dot(m_p, q, l);
                if (!(pq > 0.0)) {
                    progress.indefinite = true;
                    return progress;
                }
                const auto alpha = static_cast<float>(m_rz.at(l) / pq);
                for (std::size_t i = l; i < m_p.size(); i += m_lanes) {
                    m_x[i] += alpha * m_p[i];
                    m_r[i] -= alpha * q[i];
                }
            }
            if (!any) {
                break;
            }
            ++progress.iterations;
            turn();
        }
        return progress;
    }
    Expected<void> takeSolution(std::span<float> x) override
    {
        std::ranges::copy(m_x, x.begin());
        if (m_faults.wrong) {
            std::ranges::fill(x, 1.0F);
        }
        if (m_faults.notNumbers) {
            x[0] = std::numeric_limits<float>::quiet_NaN();
        }
        std::ranges::fill(m_x, 0.0F);
        return {};
    }

private:
    [[nodiscard]] double dot(const std::vector<float>& a, const std::vector<float>& b,
                             std::size_t lane) const
    {
        double sum = 0.0;
        for (std::size_t i = lane; i < a.size(); i += m_lanes) {
            sum += static_cast<double>(a[i]) * b[i];
        }
        return sum;
    }
    // y += the block at component (0, 0) `at` of a group, times x.
    void block(const std::vector<float>& a, std::size_t at, const std::vector<float>& x,
               std::size_t column, std::vector<float>& y, std::size_t row) const
    {
        for (std::size_t c = 0; c < 9; ++c) {
            const float value = a[at + (c * SlicedMatrix::kSliceRows)];
            for (std::size_t l = 0; l < m_lanes; ++l) {
                y[(((3 * row) + (c % 3)) * m_lanes) + l] +=
                    value * x[(((3 * column) + (c / 3)) * m_lanes) + l];
            }
        }
    }
    [[nodiscard]] std::vector<float> times(const std::vector<float>& x) const
    {
        std::vector<float> y(x.size(), 0.0F);
        for (std::size_t row = 0; row < m_matrix.rows; ++row) {
            const std::size_t slice = row / SlicedMatrix::kSliceRows;
            const std::size_t r = row % SlicedMatrix::kSliceRows;
            for (std::size_t s = m_matrix.sliceStart[slice]; s < m_matrix.sliceStart[slice + 1];
                 s += SlicedMatrix::kSliceRows) {
                if (const std::uint32_t c = m_matrix.columns[s + r]; c != SlicedMatrix::kNone) {
                    block(m_matrix.values, (9 * s) + r, x, c, y, row);
                }
            }
        }
        return y;
    }
    [[nodiscard]] std::vector<float> precondition() const
    {
        std::vector<float> z(m_r.size(), 0.0F);
        for (std::size_t row = 0; row < m_matrix.rows; ++row) {
            const std::size_t r = row % SlicedMatrix::kSliceRows;
            block(m_matrix.inverse, (9 * (row - r)) + r, m_r, row, z, row);
        }
        const std::size_t n = 6 * std::size_t{m_matrix.groups};
        for (std::size_t l = 0; l < m_lanes && n > 0; ++l) {
            std::vector<float> sums(n, 0.0F);
            for (std::size_t g = 0; g < m_matrix.groups; ++g) {
                for (std::size_t m = m_matrix.groupStart[g]; m < m_matrix.groupStart[g + 1]; ++m) {
                    const std::size_t row = m_matrix.members[m];
                    for (std::size_t c = 0; c < 3; ++c) {
                        for (std::size_t k = 0; k < 6; ++k) {
                            sums[(6 * g) + k] +=
                                motion(row, c, k) * m_r[(((3 * row) + c) * m_lanes) + l];
                        }
                    }
                }
            }
            std::vector<float> moves(n, 0.0F);
            for (std::size_t i = 0; i < n; ++i) {
                for (std::size_t j = 0; j < n; ++j) {
                    moves[i] += m_matrix.coarseInverse[(i * n) + j] * sums[j];
                }
            }
            for (std::size_t row = 0; row < m_matrix.rows; ++row) {
                const std::size_t g = m_matrix.groupOf[row];
                for (std::size_t c = 0; c < 3 && g != SlicedMatrix::kNone; ++c) {
                    for (std::size_t k = 0; k < 6; ++k) {
                        z[(((3 * row) + c) * m_lanes) + l] +=
                            motion(row, c, k) * moves[(6 * g) + k];
                    }
                }
            }
        }
        return z;
    }
    // The component c of the motion k of a group, at a row: e_k, or e_k x arm.
    [[nodiscard]] float motion(std::size_t row, std::size_t c, std::size_t k) const
    {
        const float* arm = &m_matrix.arm[4 * row];
        const auto mask = static_cast<unsigned>(arm[3]);
        if ((mask >> c & 1U) == 0) {
            return 0.0F;
        }
        if (k < 3) {
            return k == c ? 1.0F : 0.0F;
        }
        const std::size_t axis = k - 3;
        if ((mask >> 3U & 1U) == 0 || axis == c) {
            return 0.0F;
        }
        return (axis + 1) % 3 == c ? -arm[3 - axis - c] : arm[3 - axis - c];
    }

    SlicedMatrix m_matrix;
    DeviceFaults m_faults;
    std::size_t m_lanes = 1;
    std::vector<float> m_x, m_p, m_r;
    std::array<double, kMostLanes> m_rz{};
    bool m_starting = false;
    int m_calls = 0;
};

class SimulatedAccelerator final : public SparseAccelerator
{
public:
    explicit SimulatedAccelerator(DeviceFaults faults = {})
        : m_faults(std::move(faults))
    {}
    Expected<std::unique_ptr<AcceleratedMatrix>> load(const SlicedMatrix& matrix,
                                                      const RunControl& /*control*/) override
    {
        if (m_faults.noDevice) {
            return makeError("No GPU was found.");
        }
        return std::make_unique<SimulatedMatrix>(matrix, m_faults);
    }
    [[nodiscard]] std::string name() const override { return "Simulated"; }

private:
    DeviceFaults m_faults;
};

} // namespace fem::core::test
