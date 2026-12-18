#pragma once

// Feature 020 (design §5.4; REQ-020-05, 15, 17; NFR-020-02): the pairs of a
// DXF file, a group code and its value, with the line they are on.

#include <fem/geom/cad_exchange.hpp>

#include <tl/expected.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace fem::io::detail {

// What a group code holds (the table of group codes of the DXF reference).
enum class DxfValue : std::uint8_t { Text, Double, Integer, Handle };
[[nodiscard]] DxfValue dxfValueOf(int code) noexcept;

struct DxfPair
{
    int code = 0;
    std::string_view value; // without the line break; blanks kept for text
    std::size_t line = 0;   // of the group code, from 1

    [[nodiscard]] double number() const;        // a Double value (checked by the lexer)
    [[nodiscard]] std::int64_t integer() const; // an Integer value (checked by the lexer)
    [[nodiscard]] std::string_view trimmed() const noexcept;
};

// The pairs of `text` one after the other. A group code that is not a
// number gives Corrupt, a value missing at the end Truncated, a number that
// does not read as one Corrupt; each with the line.
class DxfLexer
{
public:
    explicit DxfLexer(std::string_view text) noexcept;

    // The next pair; std::nullopt at the end of the text.
    [[nodiscard]] tl::expected<std::optional<DxfPair>, geom::CadReadError> next();
    // The pair last given comes again with the next call.
    void unread() noexcept;
    // How far into the text, 0 to 1.
    [[nodiscard]] double fraction() const noexcept;

private:
    [[nodiscard]] bool nextLine(std::string_view& line) noexcept;

    std::string_view m_text;
    std::size_t m_offset = 0;
    std::size_t m_line = 0;
    std::optional<DxfPair> m_last;
    bool m_again = false;
};

// The encoding of the text of a DXF: UTF-8 from AC1021 (2007) on, else the
// code page of $DWGCODEPAGE (only ANSI_1252 is read; the others give
// U+FFFD above 127).
enum class DxfEncoding : std::uint8_t { Utf8, Ansi1252, Other };

// `raw` in UTF-8, with the \U+XXXX escapes decoded; `lossy` is set when a
// byte could not be read (left as U+FFFD).
[[nodiscard]] std::string decodeDxfText(std::string_view raw, DxfEncoding encoding, bool& lossy);

} // namespace fem::io::detail
