#include <fem/render/colormap.hpp>
#include <fem/render/quality_display.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace fem::render {

namespace {

constexpr Rgba kRgbMask = 0x00FFFFFFU; // alpha 0, as elementColors

// The colormap position of a value: 0 (blue) at `best`, 1 (red) at `worst`,
// clamped; +-inf goes to the nearer end. An empty range is all best.
double worstFraction(double value, double worst, double best) noexcept
{
    const double span = worst - best;
    if (span == 0.0 || !std::isfinite(span)) {
        if (std::isinf(value)) {
            // The side of `worst`: lower or higher than `best`.
            return (value > best) == (worst > best) ? 1.0 : 0.0;
        }
        return 0.0;
    }
    const double t = (value - best) / span;
    if (std::isnan(t)) {
        return 0.0;
    }
    return std::clamp(t, 0.0, 1.0);
}

} // namespace

std::vector<Rgba> qualityColors(const QualityDisplay& display, ColorMode mode,
                                std::span<const Rgba> base)
{
    const std::vector<float>* values = display.values.get();
    const std::vector<QualityMark>* marks = display.marks.get();
    std::size_t count = base.size();
    if (mode == ColorMode::ByQuality && values != nullptr) {
        count = std::max(count, values->size());
    }

    std::vector<Rgba> colors(count, kNoGroupColor);
    for (std::size_t e = 0; e < count; ++e) {
        if (mode == ColorMode::ByQuality) {
            // REQ-023-10: the value on the colormap, red the worst.
            const double value = values != nullptr && e < values->size()
                                     ? static_cast<double>((*values)[e])
                                     : std::nan("");
            if (!std::isnan(value)) {
                colors[e] =
                    colormapColor(worstFraction(value, display.worst, display.best)) & kRgbMask;
            }
        } else if (e < base.size()) {
            colors[e] = base[e];
        }
        // REQ-023-09: the marks on top, in every mode.
        const QualityMark mark =
            marks != nullptr && e < marks->size() ? (*marks)[e] : QualityMark::None;
        if (mark == QualityMark::Inverted) {
            colors[e] = kInvertedColor;
        } else if (mark == QualityMark::Poor && display.highlight) {
            colors[e] = kPoorColor;
        }
    }
    return colors;
}

} // namespace fem::render
