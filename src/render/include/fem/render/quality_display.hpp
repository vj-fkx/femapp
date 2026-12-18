#pragma once

// Feature 023 (design §4, §5.3; ADR 0022): what the viewport needs to color
// a mesh by its quality and to highlight its poor elements. The app fills it
// from mesher::MeshQuality; render does not depend on mesher.

#include <fem/render/display_options.hpp>
#include <fem/render/mesh_scene.hpp>

#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace fem::render {

enum class QualityMark : std::uint8_t { None, Poor, Inverted };

inline constexpr Rgba kPoorColor = 0x00FF00FFU;     // magenta
inline constexpr Rgba kInvertedColor = 0x00202020U; // near black

struct QualityDisplay
{
    // NOLINTBEGIN(readability-redundant-member-init): designated initializers.
    std::shared_ptr<const std::vector<float>> values{};      // per element; NaN = none
    std::shared_ptr<const std::vector<QualityMark>> marks{}; // per element
    // NOLINTEND(readability-redundant-member-init)
    double worst = 0.0;     // red end of the colormap
    double best = 1.0;      // blue end
    bool highlight = false; // REQ-023-09: Poor in kPoorColor in every mode
};

// REQ-023-09, 10: the color of every element (alpha 0). ColorMode::ByQuality:
// the value on the colormap from `best` (blue) to `worst` (red), +-inf as
// the nearer end, NaN in kNoGroupColor; other modes: `base`. Then, in every
// mode, Inverted in kInvertedColor always, and Poor in kPoorColor while
// `highlight` is on. Missing values or marks count as NaN and None.
[[nodiscard]] std::vector<Rgba> qualityColors(const QualityDisplay& display, ColorMode mode,
                                              std::span<const Rgba> base);

} // namespace fem::render
