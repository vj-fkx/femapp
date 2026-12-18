#pragma once

// Feature 020 (design §5.5, §5.6; REQ-020-17, 24): the colors of DXF: the
// AutoCAD Color Index (ACI) and the true color.

#include <fem/geom/drawing.hpp>

#include <cstdint>
#include <optional>

namespace fem::io::detail {

// ACI 1 to 255; std::nullopt for 0 (ByBlock), 256 (ByLayer) and the rest.
[[nodiscard]] std::optional<geom::Color> aciColor(int index);
// The ACI of exactly `color`, if one has it.
[[nodiscard]] std::optional<int> aciOf(const geom::Color& color);
// The group code 420: 0x00RRGGBB.
[[nodiscard]] geom::Color trueColor(std::int64_t value);
[[nodiscard]] std::int64_t trueColorValue(const geom::Color& color);

} // namespace fem::io::detail
