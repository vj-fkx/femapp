#include <fem/geom/cad_exchange.hpp>

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <string>
#include <string_view>

// Feature 020 (design §4, §5.1): the parts of the exchange without
// OpenCASCADE.

namespace fem::geom {

namespace {

constexpr std::size_t kMaxNames = 20;

constexpr std::string_view kBom = "\xEF\xBB\xBF";
constexpr std::string_view kBlanks = " \t\r\n\f\v";

[[nodiscard]] bool isDigit(char c) noexcept
{
    return c >= '0' && c <= '9';
}

[[nodiscard]] std::string_view withoutBom(std::string_view text) noexcept
{
    if (text.starts_with(kBom)) {
        text.remove_prefix(kBom.size());
    }
    return text;
}

[[nodiscard]] std::string_view trimmed(std::string_view text) noexcept
{
    const std::size_t first = text.find_first_not_of(kBlanks);
    if (first == std::string_view::npos) {
        return {};
    }
    const std::size_t last = text.find_last_not_of(kBlanks);
    return text.substr(first, last - first + 1);
}

// Splits off the next line of `text` (without its CR LF or LF); false at
// the end.
[[nodiscard]] bool nextLine(std::string_view& text, std::string_view& line) noexcept
{
    if (text.empty()) {
        return false;
    }
    const std::size_t end = text.find('\n');
    line = text.substr(0, end);
    text.remove_prefix(end == std::string_view::npos ? text.size() : end + 1);
    if (line.ends_with('\r')) {
        line.remove_suffix(1);
    }
    return true;
}

// "AC1015" and the like: the version string a DWG starts with.
[[nodiscard]] bool isDwg(std::string_view text) noexcept
{
    return text.size() >= 6 && text.starts_with("AC10") && isDigit(text[4]) && isDigit(text[5]);
}

// The first line that is not blank has "S" in the column 73 and at most
// 80 columns.
[[nodiscard]] bool isIges(std::string_view text) noexcept
{
    constexpr std::size_t kSectionColumn = 72; // column 73, from 0
    constexpr std::size_t kLineLength = 80;
    std::string_view line;
    while (nextLine(text, line)) {
        if (trimmed(line).empty()) {
            continue;
        }
        return line.size() > kSectionColumn && line.size() <= kLineLength &&
               line[kSectionColumn] == 'S';
    }
    return false;
}

// The first pair that is not a "999" comment is "0" / "SECTION".
[[nodiscard]] bool isDxf(std::string_view text) noexcept
{
    std::string_view code;
    std::string_view value;
    while (nextLine(text, code)) {
        if (trimmed(code).empty()) {
            continue;
        }
        if (!nextLine(text, value)) {
            return false;
        }
        if (trimmed(code) == "999") {
            continue;
        }
        return trimmed(code) == "0" && trimmed(value) == "SECTION";
    }
    return false;
}

} // namespace

void CadReport::skip(std::string_view type, CadSkip reason, std::size_t count,
                     std::string_view name)
{
    auto entry = std::ranges::find_if(
        skipped, [&](const CadSkipped& s) { return s.reason == reason && s.type == type; });
    if (entry == skipped.end()) {
        skipped.push_back(CadSkipped{.type = std::string(type), .reason = reason});
        entry = std::prev(skipped.end());
    }
    entry->count += count;
    if (!name.empty() && entry->names.size() < kMaxNames) {
        entry->names.emplace_back(name);
    }
}

tl::expected<CadFormat, CadReadError> cadFormatOf(std::string_view head)
{
    head = withoutBom(head);
    if (head.starts_with("AutoCAD Binary DXF")) {
        return tl::unexpected(CadReadError{.reason = CadReadReason::UnsupportedVersion,
                                           .detail = std::string(kBinaryDxfFormat)});
    }
    if (isDwg(head)) {
        return tl::unexpected(CadReadError{.reason = CadReadReason::UnsupportedVersion,
                                           .detail = std::string(kDwgFormat)});
    }
    const std::string_view text =
        head.substr(std::min(head.size(), head.find_first_not_of(kBlanks)));
    if (text.starts_with("ISO-10303-21;")) {
        return CadFormat::Step;
    }
    if (isIges(head)) {
        return CadFormat::Iges;
    }
    if (isDxf(head)) {
        return CadFormat::Dxf;
    }
    return tl::unexpected(CadReadError{.reason = CadReadReason::WrongFormat});
}

} // namespace fem::geom
