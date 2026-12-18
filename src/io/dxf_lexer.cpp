#include "dxf_lexer.hpp"

#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>

// Feature 020 (design §5.4): the pairs of a DXF file.

namespace fem::io::detail {

namespace {

constexpr std::string_view kBlanks = " \t\r\f\v";
constexpr char32_t kReplacement = 0xFFFD;

[[nodiscard]] std::string_view trim(std::string_view text) noexcept
{
    const std::size_t first = text.find_first_not_of(kBlanks);
    if (first == std::string_view::npos) {
        return {};
    }
    return text.substr(first, text.find_last_not_of(kBlanks) - first + 1);
}

[[nodiscard]] std::optional<double> readDouble(std::string_view text) noexcept
{
    text = trim(text);
    if (text.starts_with('+')) {
        text.remove_prefix(1);
    }
    double value = 0.0;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error != std::errc{} || end != text.data() + text.size() || text.empty() ||
        !std::isfinite(value)) {
        return std::nullopt;
    }
    return value;
}

[[nodiscard]] std::optional<std::int64_t> readInteger(std::string_view text) noexcept
{
    text = trim(text);
    if (text.starts_with('+')) {
        text.remove_prefix(1);
    }
    std::int64_t value = 0;
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
    if (error == std::errc{} && end == text.data() + text.size() && !text.empty()) {
        return value;
    }
    // Some writers put a decimal point in integers ("1.0").
    const auto real = readDouble(text);
    constexpr double kLimit = 9.0e18;
    if (real && *real == std::trunc(*real) && std::abs(*real) < kLimit) {
        return static_cast<std::int64_t>(*real);
    }
    return std::nullopt;
}

[[nodiscard]] bool inRange(int code, int low, int high) noexcept
{
    return code >= low && code <= high;
}

void appendUtf8(std::string& out, char32_t c)
{
    if (c < 0x80) {
        out += static_cast<char>(c);
    } else if (c < 0x800) {
        out += static_cast<char>(0xC0 | (c >> 6));
        out += static_cast<char>(0x80 | (c & 0x3F));
    } else if (c < 0x10000) {
        out += static_cast<char>(0xE0 | (c >> 12));
        out += static_cast<char>(0x80 | ((c >> 6) & 0x3F));
        out += static_cast<char>(0x80 | (c & 0x3F));
    } else {
        out += static_cast<char>(0xF0 | (c >> 18));
        out += static_cast<char>(0x80 | ((c >> 12) & 0x3F));
        out += static_cast<char>(0x80 | ((c >> 6) & 0x3F));
        out += static_cast<char>(0x80 | (c & 0x3F));
    }
}

// Windows-1252 from 0x80 to 0x9F; above, Latin-1. 0 where it has no character.
constexpr std::array<char32_t, 32> kWindows1252{
    0x20AC, 0,      0x201A, 0x0192, 0x201E, 0x2026, 0x2020, 0x2021, 0x02C6, 0x2030, 0x0160,
    0x2039, 0x0152, 0,      0x017D, 0,      0,      0x2018, 0x2019, 0x201C, 0x201D, 0x2022,
    0x2013, 0x2014, 0x02DC, 0x2122, 0x0161, 0x203A, 0x0153, 0,      0x017E, 0x0178};

// The length of the UTF-8 sequence at `text`, 0 when it is not one.
[[nodiscard]] std::size_t utf8Length(std::string_view text) noexcept
{
    const auto byte = [&](std::size_t i) { return static_cast<unsigned char>(text[i]); };
    const unsigned char lead = byte(0);
    std::size_t length = 0;
    if (lead >= 0xC2 && lead <= 0xDF) {
        length = 2;
    } else if (lead >= 0xE0 && lead <= 0xEF) {
        length = 3;
    } else if (lead >= 0xF0 && lead <= 0xF4) {
        length = 4;
    } else {
        return 0;
    }
    if (text.size() < length) {
        return 0;
    }
    for (std::size_t i = 1; i < length; ++i) {
        if ((byte(i) & 0xC0) != 0x80) {
            return 0;
        }
    }
    return length;
}

[[nodiscard]] int hexDigit(char c) noexcept
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

// "\U+XXXX" at the start of `text`: the character, or none.
[[nodiscard]] std::optional<char32_t> escapeAt(std::string_view text) noexcept
{
    constexpr std::size_t kLength = 7;
    if (text.size() < kLength || text[0] != '\\' || (text[1] != 'U' && text[1] != 'u') ||
        text[2] != '+') {
        return std::nullopt;
    }
    char32_t value = 0;
    for (std::size_t i = 3; i < kLength; ++i) {
        const int digit = hexDigit(text[i]);
        if (digit < 0) {
            return std::nullopt;
        }
        value = (value << 4) | static_cast<char32_t>(digit);
    }
    return value;
}

} // namespace

DxfValue dxfValueOf(int code) noexcept
{
    if (inRange(code, 10, 59) || inRange(code, 110, 149) || inRange(code, 210, 239) ||
        inRange(code, 460, 469) || inRange(code, 1010, 1059)) {
        return DxfValue::Double;
    }
    if (inRange(code, 60, 99) || inRange(code, 160, 179) || inRange(code, 270, 299) ||
        inRange(code, 370, 389) || inRange(code, 400, 409) || inRange(code, 420, 429) ||
        inRange(code, 440, 459) || inRange(code, 1060, 1071)) {
        return DxfValue::Integer;
    }
    if (code == 5 || code == 105 || inRange(code, 320, 369) || inRange(code, 390, 399) ||
        inRange(code, 480, 481)) {
        return DxfValue::Handle;
    }
    return DxfValue::Text;
}

double DxfPair::number() const
{
    return readDouble(value).value_or(0.0);
}

std::int64_t DxfPair::integer() const
{
    return readInteger(value).value_or(0);
}

std::string_view DxfPair::trimmed() const noexcept
{
    return trim(value);
}

DxfLexer::DxfLexer(std::string_view text) noexcept
    : m_text(text)
{
    constexpr std::string_view kBom = "\xEF\xBB\xBF";
    if (m_text.starts_with(kBom)) {
        m_offset = kBom.size();
    }
}

bool DxfLexer::nextLine(std::string_view& line) noexcept
{
    if (m_offset >= m_text.size()) {
        return false;
    }
    const std::size_t end = m_text.find('\n', m_offset);
    const std::size_t stop = end == std::string_view::npos ? m_text.size() : end;
    line = m_text.substr(m_offset, stop - m_offset);
    if (line.ends_with('\r')) {
        line.remove_suffix(1);
    }
    m_offset = end == std::string_view::npos ? m_text.size() : end + 1;
    ++m_line;
    return true;
}

tl::expected<std::optional<DxfPair>, geom::CadReadError> DxfLexer::next()
{
    if (m_again) {
        m_again = false;
        return m_last;
    }
    std::string_view codeLine;
    // Blank lines between pairs are let through (a file ending in one).
    do {
        if (!nextLine(codeLine)) {
            return std::optional<DxfPair>{};
        }
    } while (trim(codeLine).empty() && m_offset < m_text.size());
    if (trim(codeLine).empty()) {
        return std::optional<DxfPair>{};
    }
    const std::size_t line = m_line;
    const auto code = readInteger(codeLine);
    if (!code || *code < -32768 || *code > 32767) {
        return tl::unexpected(
            geom::CadReadError{.reason = geom::CadReadReason::Corrupt,
                               .line = line,
                               .detail = "group code " + std::string(trim(codeLine))});
    }
    std::string_view value;
    if (!nextLine(value)) {
        return tl::unexpected(geom::CadReadError{.reason = geom::CadReadReason::Truncated,
                                                 .line = line,
                                                 .detail = "group code " + std::to_string(*code)});
    }
    const int group = static_cast<int>(*code);
    const DxfValue kind = dxfValueOf(group);
    if ((kind == DxfValue::Double && !readDouble(value)) ||
        (kind == DxfValue::Integer && !readInteger(value))) {
        return tl::unexpected(geom::CadReadError{.reason = geom::CadReadReason::Corrupt,
                                                 .line = line + 1,
                                                 .detail = "group code " + std::to_string(group) +
                                                           ": " + std::string(trim(value))});
    }
    m_last = DxfPair{.code = group, .value = value, .line = line};
    return m_last;
}

void DxfLexer::unread() noexcept
{
    m_again = m_last.has_value();
}

double DxfLexer::fraction() const noexcept
{
    return m_text.empty() ? 1.0
                          : static_cast<double>(m_offset) / static_cast<double>(m_text.size());
}

std::string decodeDxfText(std::string_view raw, DxfEncoding encoding, bool& lossy)
{
    std::string out;
    out.reserve(raw.size());
    std::size_t i = 0;
    while (i < raw.size()) {
        if (const auto escaped = escapeAt(raw.substr(i))) {
            appendUtf8(out, *escaped);
            i += 7;
            continue;
        }
        const auto byte = static_cast<unsigned char>(raw[i]);
        if (byte < 0x80) {
            out += raw[i];
            ++i;
            continue;
        }
        if (encoding == DxfEncoding::Utf8) {
            const std::size_t length = utf8Length(raw.substr(i));
            if (length > 0) {
                out.append(raw.substr(i, length));
                i += length;
                continue;
            }
            appendUtf8(out, kReplacement);
            lossy = true;
        } else if (encoding == DxfEncoding::Ansi1252) {
            const char32_t c = byte < 0xA0 ? kWindows1252[byte - 0x80] : char32_t{byte};
            appendUtf8(out, c == 0 ? kReplacement : c);
            lossy = lossy || c == 0;
        } else {
            appendUtf8(out, kReplacement);
            lossy = true;
        }
        ++i;
    }
    return out;
}

} // namespace fem::io::detail
