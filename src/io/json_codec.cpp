#include "json_codec.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fem::io::detail {

namespace {

constexpr std::string_view kAlphabet =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
constexpr std::uint8_t kInvalid = 0xFF;

constexpr std::array<std::uint8_t, 256> makeDecodeTable()
{
    std::array<std::uint8_t, 256> table{};
    table.fill(kInvalid);
    for (std::size_t i = 0; i < kAlphabet.size(); ++i) {
        table[static_cast<unsigned char>(kAlphabet[i])] = static_cast<std::uint8_t>(i);
    }
    return table;
}

constexpr std::array<std::uint8_t, 256> kDecode = makeDecodeTable();

// RFC 6901: "~" becomes "~0" and "/" becomes "~1".
std::string escapePointerToken(std::string_view token)
{
    std::string escaped;
    escaped.reserve(token.size());
    for (const char c : token) {
        if (c == '~') {
            escaped += "~0";
        } else if (c == '/') {
            escaped += "~1";
        } else {
            escaped += c;
        }
    }
    return escaped;
}

std::string typeName(const Json& value)
{
    return value.type_name();
}

} // namespace

std::string encodeBase64(std::span<const std::uint8_t> bytes)
{
    std::string text;
    text.reserve((bytes.size() + 2) / 3 * 4);
    std::size_t i = 0;
    for (; i + 3 <= bytes.size(); i += 3) {
        const std::uint32_t group =
            (std::uint32_t{bytes[i]} << 16) | (std::uint32_t{bytes[i + 1]} << 8) | bytes[i + 2];
        text += kAlphabet[(group >> 18) & 0x3F];
        text += kAlphabet[(group >> 12) & 0x3F];
        text += kAlphabet[(group >> 6) & 0x3F];
        text += kAlphabet[group & 0x3F];
    }
    const std::size_t rest = bytes.size() - i;
    if (rest == 1) {
        const std::uint32_t group = std::uint32_t{bytes[i]} << 16;
        text += kAlphabet[(group >> 18) & 0x3F];
        text += kAlphabet[(group >> 12) & 0x3F];
        text += "==";
    } else if (rest == 2) {
        const std::uint32_t group =
            (std::uint32_t{bytes[i]} << 16) | (std::uint32_t{bytes[i + 1]} << 8);
        text += kAlphabet[(group >> 18) & 0x3F];
        text += kAlphabet[(group >> 12) & 0x3F];
        text += kAlphabet[(group >> 6) & 0x3F];
        text += '=';
    }
    return text;
}

std::optional<std::vector<std::uint8_t>> decodeBase64(std::string_view text)
{
    if (text.size() % 4 != 0) {
        return std::nullopt;
    }
    std::vector<std::uint8_t> bytes;
    bytes.reserve(text.size() / 4 * 3);
    for (std::size_t i = 0; i < text.size(); i += 4) {
        const bool last = i + 4 == text.size();
        const std::size_t padding = !last ? 0
                                          : (text[i + 3] != '='   ? 0
                                             : text[i + 2] != '=' ? 1
                                                                  : 2);
        std::uint32_t group = 0;
        for (std::size_t k = 0; k < 4; ++k) {
            if (k >= 4 - padding) {
                group <<= 6;
                continue;
            }
            const std::uint8_t sextet = kDecode[static_cast<unsigned char>(text[i + k])];
            if (sextet == kInvalid) {
                return std::nullopt; // includes "=" anywhere but the end
            }
            group = (group << 6) | sextet;
        }
        // The bits under the padding must be zero (canonical encoding).
        if ((padding == 1 && (group & 0xFF) != 0) || (padding == 2 && (group & 0xFFFF) != 0)) {
            return std::nullopt;
        }
        bytes.push_back(static_cast<std::uint8_t>(group >> 16));
        if (padding < 2) {
            bytes.push_back(static_cast<std::uint8_t>(group >> 8));
        }
        if (padding < 1) {
            bytes.push_back(static_cast<std::uint8_t>(group));
        }
    }
    return bytes;
}

Json writeNumber(double value)
{
    if (std::isnan(value)) {
        return "nan";
    }
    if (std::isinf(value)) {
        return value > 0.0 ? "inf" : "-inf";
    }
    return value;
}

Json writeVariant(std::string_view name, Json value)
{
    Json object = Json::object();
    object[std::string(name)] = std::move(value);
    return object;
}

JsonReader::JsonReader(const Json& value, std::string pointer)
    : m_value(&value)
    , m_pointer(std::move(pointer))
{}

CodecError JsonReader::error(CodecError::Kind kind, std::string detail) const
{
    return CodecError{.kind = kind, .where = m_pointer, .detail = std::move(detail)};
}

CodecError JsonReader::errorAt(std::string_view key, CodecError::Kind kind,
                               std::string detail) const
{
    return CodecError{.kind = kind,
                      .where = m_pointer + "/" + escapePointerToken(key),
                      .detail = std::move(detail)};
}

bool JsonReader::has(std::string_view key) const
{
    return m_value->is_object() && m_value->contains(key);
}

Decoded<JsonReader> JsonReader::at(std::string_view key) const
{
    if (!m_value->is_object()) {
        return tl::unexpected(
            error(CodecError::Kind::WrongType, "expected an object, found " + typeName(*m_value)));
    }
    const auto found = m_value->find(key);
    if (found == m_value->end()) {
        return tl::unexpected(errorAt(key, CodecError::Kind::MissingField, "missing field"));
    }
    return JsonReader(*found, m_pointer + "/" + escapePointerToken(key));
}

Decoded<std::size_t> JsonReader::size() const
{
    if (!m_value->is_array()) {
        return tl::unexpected(
            error(CodecError::Kind::WrongType, "expected an array, found " + typeName(*m_value)));
    }
    return m_value->size();
}

Decoded<JsonReader> JsonReader::at(std::size_t index) const
{
    const auto count = size();
    if (!count) {
        return tl::unexpected(count.error());
    }
    if (index >= *count) {
        return tl::unexpected(
            errorAt(std::to_string(index), CodecError::Kind::MissingField, "missing element"));
    }
    return JsonReader((*m_value)[index], m_pointer + "/" + std::to_string(index));
}

Decoded<std::vector<JsonReader>> JsonReader::elements() const
{
    const auto count = size();
    if (!count) {
        return tl::unexpected(count.error());
    }
    std::vector<JsonReader> readers;
    readers.reserve(*count);
    for (std::size_t i = 0; i < *count; ++i) {
        readers.emplace_back((*m_value)[i], m_pointer + "/" + std::to_string(i));
    }
    return readers;
}

Decoded<double> JsonReader::number() const
{
    if (m_value->is_number()) {
        return m_value->get<double>();
    }
    if (m_value->is_string()) {
        const auto& text = m_value->get_ref<const std::string&>();
        if (text == "inf") {
            return std::numeric_limits<double>::infinity();
        }
        if (text == "-inf") {
            return -std::numeric_limits<double>::infinity();
        }
        if (text == "nan") {
            return std::numeric_limits<double>::quiet_NaN();
        }
    }
    return tl::unexpected(
        error(CodecError::Kind::WrongType, "expected a number, found " + typeName(*m_value)));
}

Decoded<bool> JsonReader::boolean() const
{
    if (!m_value->is_boolean()) {
        return tl::unexpected(
            error(CodecError::Kind::WrongType, "expected a boolean, found " + typeName(*m_value)));
    }
    return m_value->get<bool>();
}

Decoded<std::string> JsonReader::string() const
{
    if (!m_value->is_string()) {
        return tl::unexpected(
            error(CodecError::Kind::WrongType, "expected a string, found " + typeName(*m_value)));
    }
    return m_value->get<std::string>();
}

Decoded<std::int64_t> JsonReader::signedInteger() const
{
    if (m_value->is_number_unsigned()) {
        const auto value = m_value->get<std::uint64_t>();
        if (value > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
            return tl::unexpected(error(CodecError::Kind::WrongType, "integer out of range"));
        }
        return static_cast<std::int64_t>(value);
    }
    if (m_value->is_number_integer()) {
        return m_value->get<std::int64_t>();
    }
    return tl::unexpected(
        error(CodecError::Kind::WrongType, "expected an integer, found " + typeName(*m_value)));
}

Decoded<std::uint64_t> JsonReader::unsignedInteger() const
{
    if (m_value->is_number_unsigned()) {
        return m_value->get<std::uint64_t>();
    }
    if (m_value->is_number_integer()) {
        // Signed: negative, or built in memory rather than parsed.
        const auto value = m_value->get<std::int64_t>();
        if (value < 0) {
            return tl::unexpected(error(CodecError::Kind::WrongType, "integer out of range"));
        }
        return static_cast<std::uint64_t>(value);
    }
    return tl::unexpected(
        error(CodecError::Kind::WrongType, "expected an integer, found " + typeName(*m_value)));
}

Decoded<std::pair<std::string, JsonReader>> JsonReader::variant() const
{
    if (!m_value->is_object() || m_value->size() != 1) {
        return tl::unexpected(
            error(CodecError::Kind::WrongType, "expected an object with a single key"));
    }
    const auto entry = m_value->begin();
    return std::pair{entry.key(),
                     JsonReader(entry.value(), m_pointer + "/" + escapePointerToken(entry.key()))};
}

std::string_view blobTypeName(std::uint64_t subtype)
{
    switch (subtype) {
    case blobSubtype<double>():
        return blobTypeName<double>();
    case blobSubtype<std::int32_t>():
        return blobTypeName<std::int32_t>();
    case blobSubtype<std::int64_t>():
        return blobTypeName<std::int64_t>();
    case blobSubtype<std::uint64_t>():
        return blobTypeName<std::uint64_t>();
    case blobSubtype<std::uint8_t>():
        return blobTypeName<std::uint8_t>();
    default:
        return {};
    }
}

Decoded<std::span<const std::uint8_t>>
JsonReader::blobBytes(std::uint8_t subtype, std::size_t elementSize,
                      std::optional<std::size_t> expected) const
{
    const std::string expectedType(blobTypeName(subtype));
    if (!m_value->is_binary()) {
        return tl::unexpected(
            error(CodecError::Kind::WrongType,
                  "expected a blob of " + expectedType + ", found " + typeName(*m_value)));
    }
    const Json::binary_t& binary = m_value->get_binary();
    if (!binary.has_subtype() || binary.subtype() != subtype) {
        const std::string_view found =
            binary.has_subtype() ? blobTypeName(binary.subtype()) : std::string_view();
        return tl::unexpected(
            error(CodecError::Kind::InvalidBlob,
                  "expected a blob of " + expectedType + ", found " +
                      (found.empty() ? std::string("an unknown type") : std::string(found))));
    }
    if (binary.size() % elementSize != 0) {
        return tl::unexpected(
            error(CodecError::Kind::InvalidBlob, "the size is not a whole number of values"));
    }
    const std::size_t count = binary.size() / elementSize;
    if (expected && count != *expected) {
        return tl::unexpected(
            error(CodecError::Kind::InvalidBlob, "expected " + std::to_string(*expected) +
                                                     " values, found " + std::to_string(count)));
    }
    return std::span<const std::uint8_t>(binary.data(), binary.size());
}

Decoded<std::size_t> JsonReader::blobArraySize(std::optional<std::size_t> expected) const
{
    const std::size_t count = m_value->size();
    if (expected && count != *expected) {
        return tl::unexpected(
            error(CodecError::Kind::InvalidBlob, "expected " + std::to_string(*expected) +
                                                     " values, found " + std::to_string(count)));
    }
    return count;
}

} // namespace fem::io::detail
