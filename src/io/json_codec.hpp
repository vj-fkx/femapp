#pragma once

// Feature 014, design §5.1.1: the building blocks of the project tree.
// Large numeric arrays go as binary nodes in little-endian with the element
// type in the subtype (ADR 0013), non-finite numbers as strings,
// enumerations by name and variants as single-key objects. The text format
// writes the binary nodes as arrays of numbers, and the reader takes both.
// Reading keeps the JSON pointer of the value read, so that every error says
// where it is (REQ-014-07). Base64 stays here for the VTU export.

#include <nlohmann/json.hpp>
#include <tl/expected.hpp>

#include <array>
#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace fem::io::detail {

using Json = nlohmann::json;

// A failure while reading, with the JSON pointer of the offending value. The
// project reader turns it into a ProjectError.
struct CodecError
{
    enum class Kind : std::uint8_t { MissingField, WrongType, InvalidBlob, Inconsistent };
    Kind kind = Kind::WrongType;
    std::string where;  // JSON pointer, "" for the root
    std::string detail; // English, for the message
};

template <typename T>
using Decoded = tl::expected<T, CodecError>;

// --- Base64 (RFC 4648, with padding) ----------------------------------------

[[nodiscard]] std::string encodeBase64(std::span<const std::uint8_t> bytes);
// nullopt when the text is not canonical base64: a length that is not a
// multiple of 4, a character outside the alphabet, misplaced padding or
// non-zero unused bits.
[[nodiscard]] std::optional<std::vector<std::uint8_t>> decodeBase64(std::string_view text);

// --- Scalars ------------------------------------------------------------------

// Finite values as JSON numbers (nlohmann writes the shortest text that reads
// back exactly); +inf, -inf and NaN as "inf", "-inf" and "nan".
[[nodiscard]] Json writeNumber(double value);

// --- Blobs ----------------------------------------------------------------------

template <typename T>
concept BlobElement =
    std::same_as<T, double> || std::same_as<T, std::int32_t> || std::same_as<T, std::int64_t> ||
    std::same_as<T, std::uint64_t> || std::same_as<T, std::uint8_t>;

// The subtype of a blob node: 1 = f64, 2 = i32, 3 = i64, 4 = u64, 5 = u8.
template <BlobElement T>
[[nodiscard]] constexpr std::uint8_t blobSubtype()
{
    if constexpr (std::same_as<T, double>) {
        return 1;
    } else if constexpr (std::same_as<T, std::int32_t>) {
        return 2;
    } else if constexpr (std::same_as<T, std::int64_t>) {
        return 3;
    } else if constexpr (std::same_as<T, std::uint64_t>) {
        return 4;
    } else {
        return 5;
    }
}

template <BlobElement T>
[[nodiscard]] constexpr std::string_view blobTypeName()
{
    if constexpr (std::same_as<T, double>) {
        return "f64";
    } else if constexpr (std::same_as<T, std::int32_t>) {
        return "i32";
    } else if constexpr (std::same_as<T, std::int64_t>) {
        return "i64";
    } else if constexpr (std::same_as<T, std::uint64_t>) {
        return "u64";
    } else {
        return "u8";
    }
}

namespace blob {

template <BlobElement T>
using Bits = std::conditional_t<sizeof(T) == 8, std::uint64_t,
                                std::conditional_t<sizeof(T) == 4, std::uint32_t, std::uint8_t>>;

template <BlobElement T>
void appendLittleEndian(std::vector<std::uint8_t>& bytes, T value)
{
    const auto bits = std::bit_cast<Bits<T>>(value);
    for (std::size_t k = 0; k < sizeof(T); ++k) {
        bytes.push_back(static_cast<std::uint8_t>(bits >> (8 * k)));
    }
}

template <BlobElement T>
[[nodiscard]] T readLittleEndian(const std::uint8_t* bytes)
{
    Bits<T> bits = 0;
    for (std::size_t k = 0; k < sizeof(T); ++k) {
        bits = static_cast<Bits<T>>(bits | (static_cast<Bits<T>>(bytes[k]) << (8 * k)));
    }
    return std::bit_cast<T>(bits);
}

// REQ-038-14: whether a blob of this size goes to the BlobSpill of the thread
// instead of into the tree, and its node there.
[[nodiscard]] bool spills(std::size_t bytes);
[[nodiscard]] Json spilled(std::uint8_t subtype, std::span<const std::uint8_t> bytes);

} // namespace blob

// "f64", "i32", "i64", "u64", "u8", or "" for an unknown subtype.
[[nodiscard]] std::string_view blobTypeName(std::uint64_t subtype);

// A binary node with the values in little-endian and the type in the
// subtype.
template <BlobElement T>
[[nodiscard]] Json writeBlob(std::span<const T> values)
{
    std::vector<std::uint8_t> bytes;
    if constexpr (std::endian::native == std::endian::little) {
        if (blob::spills(values.size_bytes())) {
            return blob::spilled(
                blobSubtype<T>(),
                {reinterpret_cast<const std::uint8_t*>(values.data()), values.size_bytes()});
        }
        bytes.resize(values.size() * sizeof(T));
        if (!values.empty()) {
            std::memcpy(bytes.data(), values.data(), bytes.size());
        }
    } else {
        bytes.reserve(values.size() * sizeof(T));
        for (const T value : values) {
            blob::appendLittleEndian(bytes, value);
        }
    }
    return Json::binary(std::move(bytes), blobSubtype<T>());
}

// --- Enumerations -------------------------------------------------------------

// The names of an enumeration, specialized next to the code that writes it:
//   template <> struct EnumNames<core::Kind> {
//       static constexpr std::array kNames{std::pair{core::Kind::A, "A"}, ...};
//   };
template <typename E>
struct EnumNames;

template <typename E>
concept NamedEnum = std::is_enum_v<E> && requires { EnumNames<E>::kNames; };

template <NamedEnum E>
[[nodiscard]] Json writeEnum(E value)
{
    for (const auto& [enumerator, name] : EnumNames<E>::kNames) {
        if (enumerator == value) {
            return std::string(name);
        }
    }
    // Every enumerator has a name; a missing one is a bug in the table.
    return nullptr;
}

// --- Variants -------------------------------------------------------------------

// {"<name>": value}.
[[nodiscard]] Json writeVariant(std::string_view name, Json value);

// --- Reading ------------------------------------------------------------------

// A value of the document being read and its JSON pointer. Readers are cheap
// to copy and refer to the document, which must outlive them.
class JsonReader
{
public:
    explicit JsonReader(const Json& value, std::string pointer = {});

    [[nodiscard]] const Json& value() const noexcept { return *m_value; }
    [[nodiscard]] const std::string& pointer() const noexcept { return m_pointer; }

    // An error at this value, or at its member `key`.
    [[nodiscard]] CodecError error(CodecError::Kind kind, std::string detail) const;
    [[nodiscard]] CodecError errorAt(std::string_view key, CodecError::Kind kind,
                                     std::string detail) const;

    // Objects.
    [[nodiscard]] bool has(std::string_view key) const;
    [[nodiscard]] Decoded<JsonReader> at(std::string_view key) const;
    // Arrays.
    [[nodiscard]] Decoded<std::size_t> size() const;
    [[nodiscard]] Decoded<JsonReader> at(std::size_t index) const;
    // The elements of an array.
    [[nodiscard]] Decoded<std::vector<JsonReader>> elements() const;

    // Scalars. number() also takes "inf", "-inf" and "nan"; integer() takes
    // only JSON integers within the range of T.
    [[nodiscard]] Decoded<double> number() const;
    [[nodiscard]] Decoded<bool> boolean() const;
    [[nodiscard]] Decoded<std::string> string() const;
    template <std::integral T>
    [[nodiscard]] Decoded<T> integer() const;

    template <NamedEnum E>
    [[nodiscard]] Decoded<E> enumeration() const;

    // A single-key object: the key and its value.
    [[nodiscard]] Decoded<std::pair<std::string, JsonReader>> variant() const;

    // A blob of T: a binary node of its subtype, or an array of numbers (the
    // text format) with integers within T, or, for doubles, numbers and
    // "inf", "-inf" and "nan". With `expectedCount`, its count must be that.
    template <BlobElement T>
    [[nodiscard]] Decoded<std::vector<T>>
    blob(std::optional<std::size_t> expectedCount = std::nullopt) const;

private:
    // The bytes of a binary node of `subtype`, its size checked.
    [[nodiscard]] Decoded<std::span<const std::uint8_t>>
    blobBytes(std::uint8_t subtype, std::size_t elementSize,
              std::optional<std::size_t> expected) const;
    // The count of an array blob, checked against `expected`.
    [[nodiscard]] Decoded<std::size_t> blobArraySize(std::optional<std::size_t> expected) const;
    [[nodiscard]] Decoded<std::int64_t> signedInteger() const;
    [[nodiscard]] Decoded<std::uint64_t> unsignedInteger() const;

    const Json* m_value;
    std::string m_pointer;
};

template <std::integral T>
Decoded<T> JsonReader::integer() const
{
    if constexpr (std::is_signed_v<T>) {
        const auto value = signedInteger();
        if (!value) {
            return tl::unexpected(value.error());
        }
        if (*value < std::numeric_limits<T>::min() || *value > std::numeric_limits<T>::max()) {
            return tl::unexpected(error(CodecError::Kind::WrongType, "integer out of range"));
        }
        return static_cast<T>(*value);
    } else {
        const auto value = unsignedInteger();
        if (!value) {
            return tl::unexpected(value.error());
        }
        if (*value > std::numeric_limits<T>::max()) {
            return tl::unexpected(error(CodecError::Kind::WrongType, "integer out of range"));
        }
        return static_cast<T>(*value);
    }
}

template <NamedEnum E>
Decoded<E> JsonReader::enumeration() const
{
    const auto text = string();
    if (!text) {
        return tl::unexpected(text.error());
    }
    for (const auto& [enumerator, name] : EnumNames<E>::kNames) {
        if (std::string_view(name) == *text) {
            return enumerator;
        }
    }
    return tl::unexpected(error(CodecError::Kind::WrongType, "unknown name \"" + *text + "\""));
}

template <BlobElement T>
Decoded<std::vector<T>> JsonReader::blob(std::optional<std::size_t> expectedCount) const
{
    if (m_value->is_array()) {
        const auto count = blobArraySize(expectedCount);
        if (!count) {
            return tl::unexpected(count.error());
        }
        std::vector<T> values;
        values.reserve(*count);
        for (std::size_t i = 0; i < *count; ++i) {
            const JsonReader element((*m_value)[i], m_pointer + "/" + std::to_string(i));
            Decoded<T> value = [&element] {
                if constexpr (std::same_as<T, double>) {
                    return element.number();
                } else {
                    return element.integer<T>();
                }
            }();
            if (!value) {
                CodecError failure = std::move(value).error();
                failure.kind = CodecError::Kind::InvalidBlob;
                return tl::unexpected(std::move(failure));
            }
            values.push_back(*value);
        }
        return values;
    }
    const auto bytes = blobBytes(blobSubtype<T>(), sizeof(T), expectedCount);
    if (!bytes) {
        return tl::unexpected(bytes.error());
    }
    const std::size_t count = bytes->size() / sizeof(T);
    std::vector<T> values(count);
    if constexpr (std::endian::native == std::endian::little) {
        if (count > 0) {
            std::memcpy(values.data(), bytes->data(), bytes->size());
        }
    } else {
        for (std::size_t i = 0; i < count; ++i) {
            values[i] = blob::readLittleEndian<T>(bytes->data() + i * sizeof(T));
        }
    }
    return values;
}

} // namespace fem::io::detail

// Propagates the error of a Decoded expression.
#define FEM_IO_TRY(expression)                                                                     \
    do {                                                                                           \
        if (auto result_ = (expression); !result_) {                                               \
            return tl::unexpected(std::move(result_).error());                                     \
        }                                                                                          \
    } while (false)

// Declares `variable` with the value of a Decoded expression, or propagates
// its error.
// NOLINTBEGIN(bugprone-macro-parentheses): `variable` is a declared name.
#define FEM_IO_ASSIGN(variable, expression)                                                        \
    auto variable##Result_ = (expression);                                                         \
    if (!variable##Result_) {                                                                      \
        return tl::unexpected(std::move(variable##Result_).error());                               \
    }                                                                                              \
    auto variable = std::move(*variable##Result_)
// NOLINTEND(bugprone-macro-parentheses)
