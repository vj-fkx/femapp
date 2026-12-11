#include <fem/geom/stroke_font.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <string>

namespace fem::geom {

namespace {

// A glyph of the table: its points as pairs of characters, x as a digit
// and y as a digit (0 to 9) or 'a' (-2) and 'b' (-1); the strokes are
// separated by a space.
struct GlyphData
{
    char32_t code;
    int advance;
    const char* strokes;
};

// The table, sorted by code. Written by hand for this project (MIT).
// NOLINTBEGIN(modernize-use-designated-initializers): a table of rows.
constexpr std::array<GlyphData, 101> kGlyphs{{
    // clang-format off
    {0x20, 4, ""}, // ' '
    {0x21, 1, "0903 0100"}, // '!'
    {0x22, 2, "0907 2927"}, // '"'
    {0x23, 6, "2029 4049 0363 0666"}, // '#'
    {0x24, 6, "675818070615546362511102 3930"}, // '$'
    {0x25, 6, "0069 0929270709 4262604042"}, // '%'
    {0x26, 6, "601618293948470301103063"}, // '&'
    {0x27, 1, "0907"}, // "'"
    {0x28, 3, "29070220"}, // '('
    {0x29, 3, "09272200"}, // ')'
    {0x2A, 6, "3832 0763 0367"}, // '*'
    {0x2B, 6, "3832 0565"}, // '+'
    {0x2C, 2, "11100a"}, // ','
    {0x2D, 6, "0565"}, // '-'
    {0x2E, 1, "0001"}, // '.'
    {0x2F, 6, "0069"}, // '/'
    {0x30, 6, "100108195968615010 1158"}, // '0'
    {0x31, 6, "173930 1050"}, // '1'
    {0x32, 6, "08195968660060"}, // '2'
    {0x33, 6, "08195968665525 556461501001"}, // '3'
    {0x34, 6, "50590363"}, // '4'
    {0x35, 6, "690905556461501001"}, // '5'
    {0x36, 6, "59290701105061645505"}, // '6'
    {0x37, 6, "096920"}, // '7'
    {0x38, 6, "15060819596866551504011050616455"}, // '8'
    {0x39, 6, "64140508195968624010"}, // '9'
    {0x3A, 1, "0605 0100"}, // ':'
    {0x3B, 2, "1615 11100a"}, // ';'
    {0x3C, 6, "680562"}, // '<'
    {0x3D, 6, "0363 0767"}, // '='
    {0x3E, 6, "086502"}, // '>'
    {0x3F, 6, "08195968663433 3130"}, // '?'
    {0x40, 6, "434626151423536468591908011050"}, // '@'
    {0x41, 6, "003960 1353"}, // 'A'
    {0x42, 6, "00095968665505 5564615000"}, // 'B'
    {0x43, 6, "6859190801105061"}, // 'C'
    {0x44, 6, "00094967624000"}, // 'D'
    {0x45, 6, "69090060 0545"}, // 'E'
    {0x46, 6, "690900 0545"}, // 'F'
    {0x47, 6, "68591908011050616434"}, // 'G'
    {0x48, 6, "0009 6069 0565"}, // 'H'
    {0x49, 6, "1959 3930 1050"}, // 'I'
    {0x4A, 6, "696150100103"}, // 'J'
    {0x4B, 6, "0009 6903 2560"}, // 'K'
    {0x4C, 6, "090060"}, // 'L'
    {0x4D, 6, "0009346960"}, // 'M'
    {0x4E, 6, "00096069"}, // 'N'
    {0x4F, 6, "100108195968615010"}, // 'O'
    {0x50, 6, "00095968655404"}, // 'P'
    {0x51, 6, "100108195968615010 3360"}, // 'Q'
    {0x52, 6, "00095968655404 3460"}, // 'R'
    {0x53, 6, "685919080615546361501001"}, // 'S'
    {0x54, 6, "0969 3930"}, // 'T'
    {0x55, 6, "090110506169"}, // 'U'
    {0x56, 6, "093069"}, // 'V'
    {0x57, 6, "0910365069"}, // 'W'
    {0x58, 6, "0960 0069"}, // 'X'
    {0x59, 6, "093569 3530"}, // 'Y'
    {0x5A, 6, "09690060"}, // 'Z'
    {0x5B, 3, "29090020"}, // '['
    {0x5C, 6, "0960"}, // '\\'
    {0x5D, 3, "09292000"}, // ']'
    {0x5E, 6, "063966"}, // '^'
    {0x5F, 6, "0b6b"}, // '_'
    {0x60, 2, "0917"}, // '`'
    {0x61, 5, "5650 5436160501103052"}, // 'a'
    {0x62, 5, "0900 0220405155462604"}, // 'b'
    {0x63, 5, "5546160501104051"}, // 'c'
    {0x64, 5, "5950 5436160501103052"}, // 'd'
    {0x65, 5, "03535546160501104051"}, // 'e'
    {0x66, 4, "49392820 0646"}, // 'f'
    {0x67, 5, "565b4a1a0b 5436160501103052"}, // 'g'
    {0x68, 5, "0900 0426465550"}, // 'h'
    {0x69, 2, "1610 1819"}, // 'i'
    {0x6A, 4, "363b2a0a 3839"}, // 'j'
    {0x6B, 5, "0900 5602 2350"}, // 'k'
    {0x6C, 3, "191120"}, // 'l'
    {0x6D, 6, "0600 0516263530 3546566560"}, // 'm'
    {0x6E, 5, "0600 0426465550"}, // 'n'
    {0x6F, 5, "100105164655514010"}, // 'o'
    {0x70, 5, "060a 0426465551402002"}, // 'p'
    {0x71, 5, "565a 5436160501103052"}, // 'q'
    {0x72, 5, "0600 033656"}, // 'r'
    {0x73, 5, "554616050413435251401001"}, // 's'
    {0x74, 4, "29213040 0646"}, // 't'
    {0x75, 5, "0601103052 5650"}, // 'u'
    {0x76, 6, "063066"}, // 'v'
    {0x77, 6, "0610345066"}, // 'w'
    {0x78, 5, "0650 0056"}, // 'x'
    {0x79, 6, "0631 662a"}, // 'y'
    {0x7A, 5, "06560050"}, // 'z'
    {0x7B, 4, "392918160514112030"}, // '{'
    {0x7C, 1, "090a"}, // '|'
    {0x7D, 4, "091928263524211000"}, // '}'
    {0x7E, 6, "041525445465"}, // '~'
    {0xB0, 4, "192938372616070819"}, // U+00B0
    {0xB1, 6, "3832 0565 0060"}, // U+00B1
    {0xB2, 4, "08192938370535"}, // U+00B2
    {0xB3, 4, "09393505 1737"}, // U+00B3
    {0xB5, 5, "060a 01103052 5650"}, // U+00B5
    {0xD8, 6, "100108195968615010 0069"}, // U+00D8
    // clang-format on
}};
// NOLINTEND(modernize-use-designated-initializers)

constexpr char32_t kUnknown = U'?';

const GlyphData* find(char32_t c)
{
    const auto at = std::ranges::lower_bound(kGlyphs, c, {}, &GlyphData::code);
    return at != kGlyphs.end() && at->code == c ? &*at : nullptr;
}

double coordinate(char c)
{
    if (c == 'a') {
        return -2.0;
    }
    if (c == 'b') {
        return -1.0;
    }
    return static_cast<double>(c - '0');
}

} // namespace

bool hasStrokeGlyph(char32_t c)
{
    return find(c) != nullptr;
}

StrokeGlyph strokeGlyph(char32_t c)
{
    const GlyphData* data = find(c);
    if (data == nullptr) {
        data = find(kUnknown);
    }
    StrokeGlyph glyph;
    glyph.advance = static_cast<double>(data->advance);
    const std::string_view text = data->strokes;
    std::vector<Vec2> stroke;
    for (std::size_t i = 0; i < text.size();) {
        if (text[i] == ' ') {
            glyph.strokes.push_back(std::move(stroke));
            stroke.clear();
            ++i;
            continue;
        }
        stroke.emplace_back(coordinate(text[i]), coordinate(text[i + 1]));
        i += 2;
    }
    if (!stroke.empty()) {
        glyph.strokes.push_back(std::move(stroke));
    }
    return glyph;
}

std::u32string decodeUtf8(std::string_view text)
{
    constexpr char32_t kReplacement = 0xFFFD;
    std::u32string out;
    out.reserve(text.size());
    std::size_t i = 0;
    while (i < text.size()) {
        const auto lead = static_cast<std::uint8_t>(text[i]);
        std::size_t length = 0;
        char32_t code = 0;
        if (lead < 0x80) {
            length = 1;
            code = lead;
        } else if ((lead & 0xE0U) == 0xC0) {
            length = 2;
            code = lead & 0x1FU;
        } else if ((lead & 0xF0U) == 0xE0) {
            length = 3;
            code = lead & 0x0FU;
        } else if ((lead & 0xF8U) == 0xF0) {
            length = 4;
            code = lead & 0x07U;
        } else {
            out.push_back(kReplacement);
            ++i;
            continue;
        }
        bool good = i + length <= text.size();
        for (std::size_t k = 1; good && k < length; ++k) {
            const auto next = static_cast<std::uint8_t>(text[i + k]);
            good = (next & 0xC0U) == 0x80;
            code = (code << 6U) | (next & 0x3FU);
        }
        if (!good) {
            out.push_back(kReplacement);
            ++i;
            continue;
        }
        out.push_back(code);
        i += length;
    }
    return out;
}

StrokeText strokeText(std::string_view text, double height)
{
    const double scale = height / kStrokeCapHeight;
    const double space = height / 6.0;
    StrokeText out;
    double x = 0.0;
    bool first = true;
    for (const char32_t c : decodeUtf8(text)) {
        if (!first) {
            x += space;
        }
        first = false;
        const StrokeGlyph glyph = strokeGlyph(c);
        for (const std::vector<Vec2>& stroke : glyph.strokes) {
            for (std::size_t i = 0; i + 1 < stroke.size(); ++i) {
                out.segments.emplace_back(Vec2(x, 0.0) + scale * stroke[i],
                                          Vec2(x, 0.0) + scale * stroke[i + 1]);
            }
        }
        x += scale * glyph.advance;
    }
    out.width = x;
    return out;
}

} // namespace fem::geom
