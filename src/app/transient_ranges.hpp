#pragma once

// Feature 034 (design 034 §4.7; REQ-034-15): what the display of a transient
// result keeps the same in every instant: the largest displacement and the
// extremes of a quantity over all the instants, each found once, on a worker
// thread, and kept. No Qt.

#include <fem/core/plane_fields.hpp>
#include <fem/core/result_sampling.hpp>
#include <fem/setup/analysis.hpp>

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace fem::app {

// The instants of a result, 0 for one without them.
[[nodiscard]] int instantCount(const setup::AnalysisResult& result);
// REQ-034-15: the time of the instant `index` (clamped), in seconds; nullopt
// without instants.
[[nodiscard]] std::optional<double> instantTime(const setup::AnalysisResult& result, int index);

// Up to `most` instants evenly spread, the last among them; the static result
// alone for another type. What a table shows (the nodes with a spring, the
// warping) is the same in every instant, though it may be zero in some, as in
// the first of a structure at rest.
[[nodiscard]] std::vector<const core::StaticResult*>
sampledInstants(const setup::AnalysisResult& result, int most = 16);

class TransientRanges
{
public:
    // The averaging counts for the stresses and strains of the 2D and 3D
    // elements only.
    struct Key
    {
        core::ResultQuantity quantity = core::ResultQuantity::UMagnitude;
        core::Averaging averaging = core::Averaging::Nodal;
        // REQ-035-10: of the stresses and strains of the shells.
        core::ShellSide side = core::ShellSide::Top;
        friend bool operator==(const Key&, const Key&) = default;
    };

    explicit TransientRanges(std::shared_ptr<const setup::AnalysisResult> result);

    [[nodiscard]] const std::shared_ptr<const setup::AnalysisResult>& result() const noexcept
    {
        return m_result;
    }

    // Finds the ranges of `keys` (and the largest displacement) that are not
    // known yet, in one pass over the instants, several at a time. False when
    // cancelled: nothing is kept. May be called from any thread.
    bool find(std::span<const Key> keys, const std::atomic<bool>* cancel = nullptr);

    // The largest displacement drawn, over the samples of the bars and the
    // nodes of the 2D and 3D elements; 0 before find().
    [[nodiscard]] double largestDisplacement() const;
    // The smallest and the largest value drawn; nullopt when not known, or
    // without any value.
    [[nodiscard]] std::optional<std::pair<double, double>> range(Key key) const;
    // The passes over the instants so far (for the tests).
    [[nodiscard]] int passes() const;

private:
    using Range = std::optional<std::pair<double, double>>;

    [[nodiscard]] const std::pair<Key, Range>* known(Key key) const;

    std::shared_ptr<const setup::AnalysisResult> m_result;
    mutable std::mutex m_mutex;
    std::optional<double> m_largest;
    std::vector<std::pair<Key, Range>> m_ranges;
    int m_passes = 0;
};

} // namespace fem::app
