// Feature 018, T05 (REQ-018-13, design §5.5): the stroke font.

#include <fem/geom/stroke_font.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <string>
#include <vector>

using fem::geom::strokeGlyph;
using fem::geom::strokeText;

namespace {

const std::vector<char32_t>& specials()
{
    static const std::vector<char32_t> codes{U'°', U'±', U'Ø', U'²', U'³', U'µ'};
    return codes;
}

} // namespace

TEST_CASE("every glyph is on the grid, with a positive advance", "[geom][stroke_font]")
{
    std::vector<char32_t> codes;
    for (char32_t c = 32; c <= 126; ++c) {
        codes.push_back(c);
    }
    codes.insert(codes.end(), specials().begin(), specials().end());
    for (const char32_t c : codes) {
        INFO("character " << static_cast<unsigned>(c));
        CHECK(fem::geom::hasStrokeGlyph(c));
        const auto glyph = strokeGlyph(c);
        CHECK(glyph.advance > 0.0);
        CHECK(glyph.advance <= fem::geom::kStrokeGridWidth);
        // Only the space has no strokes.
        CHECK(glyph.strokes.empty() == (c == U' '));
        for (const auto& stroke : glyph.strokes) {
            CHECK(stroke.size() >= 2);
            for (const auto& p : stroke) {
                CHECK(p.x() >= 0.0);
                CHECK(p.x() <= fem::geom::kStrokeGridWidth);
                CHECK(p.y() >= fem::geom::kStrokeDescent);
                CHECK(p.y() <= fem::geom::kStrokeCapHeight);
            }
        }
    }
}

TEST_CASE("an unknown character is drawn as a question mark", "[geom][stroke_font]")
{
    CHECK_FALSE(fem::geom::hasStrokeGlyph(U'€'));
    const auto unknown = strokeGlyph(U'€');
    const auto question = strokeGlyph(U'?');
    CHECK(unknown.advance == question.advance);
    CHECK(unknown.strokes == question.strokes);
    // A bad UTF-8 byte too.
    CHECK(strokeText("\xff", 9.0).width == strokeText("?", 9.0).width);
}

TEST_CASE("the width of a text is the sum of its glyphs and spaces", "[geom][stroke_font]")
{
    const double height = 2.5;
    const double scale = height / fem::geom::kStrokeCapHeight;
    const std::string text = "R12.5°";
    const auto stroked = strokeText(text, height);
    // UTF-8: six characters (the degree sign takes two bytes).
    const std::u32string chars = fem::geom::decodeUtf8(text);
    REQUIRE(chars == U"R12.5°");
    double width = 0.0;
    std::size_t segments = 0;
    for (const char32_t c : chars) {
        const auto glyph = strokeGlyph(c);
        width += scale * glyph.advance;
        for (const auto& stroke : glyph.strokes) {
            segments += stroke.size() - 1;
        }
    }
    width += 5.0 * height / 6.0;
    CHECK(stroked.width == Catch::Approx(width).epsilon(1e-14));
    CHECK(stroked.segments.size() == segments);
    // All within the box of the text.
    for (const auto& [a, b] : stroked.segments) {
        for (const auto& p : {a, b}) {
            CHECK(p.x() >= 0.0);
            CHECK(p.x() <= stroked.width);
            CHECK(p.y() >= scale * fem::geom::kStrokeDescent);
            CHECK(p.y() <= height + 1e-15);
        }
    }
    CHECK(strokeText("", height).width == 0.0);
    CHECK(strokeText(" ", height).segments.empty());
    // Ø², ³ and µ decode from UTF-8.
    CHECK(fem::geom::decodeUtf8("Ø²³µ±") == U"Ø²³µ±");
}
