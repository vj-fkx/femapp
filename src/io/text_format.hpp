#pragma once

// Feature 014 (T11): the readable project file, `.femapp.json` (design
// §5.1.3, REQ-014-19): the same tree as the binary file, as indented JSON,
// with every blob as an array of numbers, eight to a line.

#include "json_codec.hpp"

#include <tl/expected.hpp>

#include <cstddef>
#include <string>
#include <string_view>

namespace fem::io::detail {

// UTF-8 without a BOM, two spaces per level, the keys in order, a newline at
// the end. Every number goes through nlohmann's dump (the shortest text that
// reads back to the same value); in f64 blobs, +inf, -inf and NaN are
// "inf", "-inf" and "nan". Written as it goes, without copying the tree.
[[nodiscard]] std::string writeText(const Json& tree);

struct TextError
{
    std::size_t line = 0;   // 1-based
    std::size_t column = 0; // 1-based, in bytes
    std::string detail;     // nlohmann's message
};

// A syntax error with its line and column. The blobs come back as arrays,
// which JsonReader::blob reads as it reads binary nodes.
[[nodiscard]] tl::expected<Json, TextError> readText(std::string_view text);

} // namespace fem::io::detail
