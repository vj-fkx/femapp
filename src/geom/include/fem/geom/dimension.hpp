#pragma once

// Feature 018 (design §4.1, §5.1, §5.4; ADR 0016): the measure, the text,
// the plane and the drawn geometry of a dimension.

#include <fem/geom/drawing.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <utility>

namespace fem::geom {

// REQ-018-12: the standard view a dimension is made in (the app fills it
// from the view of the camera).
enum class StandardPlane : std::uint8_t { Top, Bottom, Front, Back, Left, Right };

// REQ-018-12 (design §5.1): the plane of a dimension made in `view`, as
// (normal, xAxis): the normal toward the viewer, the x axis to its right.
// Without a standard view, Top.
[[nodiscard]] std::pair<Vec3, Vec3> dimensionPlane(std::optional<StandardPlane> view);

// REQ-018-11 (design §5.1): what the dimension measures: a length times the
// scale of the style, or an angle in radians (Angular, in (0, 2 pi)).
[[nodiscard]] double measureOf(const DimensionEntity& dimension, const DimStyle& style);

// `value` with `decimals` places, a decimal point and no thousands
// separator; "-0" is "0".
[[nodiscard]] std::string formatMeasure(double value, int decimals);

// The text drawn: the measure with the places of the style (an angle in
// degrees with "°"), "R" or "Ø" before a radius or a diameter, then the
// prefix and the suffix of the style around it. A text of the user takes
// its place, with "<>" standing for it.
[[nodiscard]] std::string textOf(const DimensionEntity& dimension, const DimStyle& style);

// REQ-018-13, 14 (design §5.4): the lines, the arrows and the box of the
// text of a dimension with `style`, in its plane.
[[nodiscard]] DimensionGraphics dimensionGraphics(const DimensionEntity& dimension,
                                                  const DimStyle& style);

// The dimension with its graphics made again with `style`.
void refreshGraphics(DimensionEntity& dimension, const DimStyle& style);

} // namespace fem::geom
