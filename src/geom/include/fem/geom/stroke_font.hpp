#pragma once

// REQ-018-13 (design 018 §5.5): the stroke font of the dimension texts,
// written for this project. A glyph is a set of polylines on a grid: x from
// 0 to its advance (at most 6), y from -2 (descenders) to 9 (the height of
// the capitals; the small letters are 6 high).

#include <Eigen/Core>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fem::geom {

using Vec2 = Eigen::Vector2d;

inline constexpr double kStrokeCapHeight = 9.0;
inline constexpr double kStrokeDescent = -2.0;
inline constexpr double kStrokeGridWidth = 6.0;

struct StrokeGlyph
{
    std::vector<std::vector<Vec2>> strokes; // in grid units
    double advance = 0.0;                   // the width it takes, > 0
};

// The glyph of `c`: ASCII 32 to 126, and the degree, plus-minus, Ø, ², ³
// and µ signs; "?" for any other.
[[nodiscard]] StrokeGlyph strokeGlyph(char32_t c);

// Whether the font has a glyph of its own for `c`.
[[nodiscard]] bool hasStrokeGlyph(char32_t c);

struct StrokeText
{
    // From the start of the base line, x along the text and y up.
    std::vector<std::pair<Vec2, Vec2>> segments;
    double width = 0.0;
};

// The UTF-8 `text` with capitals `height` high: the glyphs scaled by
// height / 9, one after the other with a space of height / 6 between them.
// Bytes that are not UTF-8 count as an unknown character.
[[nodiscard]] StrokeText strokeText(std::string_view text, double height);

// The characters of a UTF-8 text (a bad byte gives U+FFFD).
[[nodiscard]] std::u32string decodeUtf8(std::string_view text);

} // namespace fem::geom
