// Feature 014 (T10): the binary project file (design §5.1.2): REQ-014-04 (the
// tree and its blobs back exactly, the same bytes when written again) and
// REQ-014-07 / AC-3 (a damaged or newer file is refused with the part and
// the byte, never read half way).

#include "binary_format.hpp"
#include "crc32.hpp"
#include "json_codec.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using Catch::Matchers::StartsWith;
using fem::io::detail::BinaryError;
using fem::io::detail::crc32;
using fem::io::detail::decodeBinary;
using fem::io::detail::encodeBinary;
using fem::io::detail::hasBinarySignature;
using fem::io::detail::Json;
using fem::io::detail::kBinaryFormatVersion;
using fem::io::detail::kBinaryMaxDepth;
using fem::io::detail::writeBlob;

namespace {

// The header fields the tests forge (design §5.1.2).
constexpr std::size_t kVersionAt = 8;
constexpr std::size_t kHeaderSizeAt = 12;
constexpr std::size_t kTreeSizeAt = 16;
constexpr std::size_t kBlobsSizeAt = 24;
constexpr std::size_t kTreeCrcAt = 32;
constexpr std::size_t kBlobsCrcAt = 36;

std::uint64_t load(const std::string& file, std::size_t at, std::size_t size)
{
    std::uint64_t value = 0;
    for (std::size_t k = 0; k < size; ++k) {
        value |= static_cast<std::uint64_t>(static_cast<std::uint8_t>(file[at + k])) << (8 * k);
    }
    return value;
}

void store(std::string& file, std::size_t at, std::uint64_t value, std::size_t size)
{
    for (std::size_t k = 0; k < size; ++k) {
        file[at + k] = static_cast<char>(static_cast<std::uint8_t>(value >> (8 * k)));
    }
}

std::uint32_t crcOf(const std::string& file, std::size_t at, std::size_t size)
{
    return crc32({reinterpret_cast<const std::uint8_t*>(file.data()) + at, size});
}

std::size_t headerSizeOf(const std::string& file)
{
    return static_cast<std::size_t>(load(file, kHeaderSizeAt, 4));
}

std::size_t treeAtOf(const std::string& file)
{
    return headerSizeOf(file);
}

std::size_t blobsAtOf(const std::string& file)
{
    return headerSizeOf(file) + static_cast<std::size_t>(load(file, kTreeSizeAt, 8));
}

// After forging a byte: the three CRC made right again, so that only the
// forged content is wrong.
void refreshCrcs(std::string& file)
{
    const std::size_t header = headerSizeOf(file);
    const auto treeSize = static_cast<std::size_t>(load(file, kTreeSizeAt, 8));
    const std::size_t blobsAt = header + treeSize;
    store(file, kTreeCrcAt, crcOf(file, header, treeSize), 4);
    store(file, kBlobsCrcAt, crcOf(file, blobsAt, file.size() - blobsAt), 4);
    store(file, header - 4, crcOf(file, 0, header - 4), 4);
}

BinaryError errorOf(std::string_view file)
{
    const auto decoded = decodeBinary(file);
    REQUIRE_FALSE(decoded.has_value());
    return decoded.error();
}

template <typename T>
Json blobOf(std::vector<T> values)
{
    return writeBlob(std::span<const T>(values));
}

// Every tag, the limits of every number, and blobs of every type, empty and
// of sizes that need padding.
Json everyTag()
{
    Json tree = Json::object();
    tree["null"] = nullptr;
    tree["false"] = false;
    tree["true"] = true;
    tree["integers"] = Json::array({Json(std::numeric_limits<std::int64_t>::min()), Json(-1),
                                    Json(std::numeric_limits<std::int64_t>::max())});
    tree["unsigned"] =
        Json::array({Json(std::uint64_t{0}), Json(std::numeric_limits<std::uint64_t>::max())});
    tree["floats"] = Json::array(
        {Json(0.1), Json(-0.0), Json(std::numeric_limits<double>::denorm_min()),
         Json(std::numeric_limits<double>::infinity()), Json(-std::numeric_limits<double>::max())});
    tree["strings"] = Json::array(
        {Json(""), Json("viga \xC3\xA0 dire\xC3\xA7\xC3\xA3o"), Json(std::string("a\0b", 3))});
    tree["empty"] = Json::object({{"array", Json::array()}, {"object", Json::object()}});
    tree["nested"] = Json::array({Json::array({Json::object({{"k", Json::array({1, 2})}})})});
    tree["blobs"] = Json::object({
        {"f64", blobOf<double>({1.5, -0.0, std::numeric_limits<double>::infinity()})},
        {"i32", blobOf<std::int32_t>({-7, 0, 2147483647})},
        {"i64", blobOf<std::int64_t>({std::numeric_limits<std::int64_t>::min()})},
        {"u64", blobOf<std::uint64_t>({std::numeric_limits<std::uint64_t>::max(), 3})},
        {"u8", blobOf<std::uint8_t>({0, 1, 255, 4, 5})},
        {"emptyF64", blobOf<double>({})},
        {"emptyU8", blobOf<std::uint8_t>({})},
    });
    return tree;
}

} // namespace

TEST_CASE("binary: a tree with every tag comes back equal and gives the same bytes", "[io][binary]")
{
    const Json tree = everyTag();
    const std::string file = encodeBinary(tree, "femapp 0.2.0");

    CHECK(hasBinarySignature(file));
    CHECK(file.size() % 8 == 0);
    CHECK(headerSizeOf(file) % 8 == 0);
    CHECK(blobsAtOf(file) % 8 == 0);
    CHECK(load(file, kVersionAt, 4) == kBinaryFormatVersion);

    const auto decoded = decodeBinary(file);
    REQUIRE(decoded.has_value());
    CHECK(decoded->writtenBy == "femapp 0.2.0");
    CHECK(decoded->tree == tree);
    // The numeric kinds of nlohmann are kept.
    CHECK(decoded->tree.at("integers").at(1).is_number_integer());
    CHECK(decoded->tree.at("unsigned").at(0).is_number_unsigned());
    CHECK(std::signbit(decoded->tree.at("floats").at(1).get<double>()));
    CHECK(decoded->tree.at("blobs").at("i32").get_binary().subtype() == 2);
    CHECK(encodeBinary(decoded->tree, decoded->writtenBy) == file);
}

TEST_CASE("binary: a NaN keeps its bits and a scalar root works", "[io][binary]")
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const std::string file = encodeBinary(Json::array({nan}), "");
    const auto decoded = decodeBinary(file);
    REQUIRE(decoded.has_value());
    CHECK(std::isnan(decoded->tree.at(0).get<double>()));
    CHECK(encodeBinary(decoded->tree, "") == file);

    const auto scalar = decodeBinary(encodeBinary(Json(42), "x"));
    REQUIRE(scalar.has_value());
    CHECK(scalar->tree == Json(42));
    CHECK(scalar->writtenBy == "x");
}

TEST_CASE("binary: the tree is read up to the deepest allowed level", "[io][binary]")
{
    const auto nested = [](std::size_t depth) {
        Json node = Json::array();
        for (std::size_t level = 1; level < depth; ++level) {
            node = Json::array({node});
        }
        return node;
    };
    const auto deepest = decodeBinary(encodeBinary(nested(kBinaryMaxDepth), ""));
    REQUIRE(deepest.has_value());
    CHECK(deepest->tree == nested(kBinaryMaxDepth));

    const BinaryError error = errorOf(encodeBinary(nested(kBinaryMaxDepth + 1), ""));
    CHECK(error.kind == BinaryError::Kind::Corrupted);
    CHECK_THAT(error.detail, ContainsSubstring("deeper than 64"));
    // The innermost array: 64 array tags and counts before it.
    const std::string file = encodeBinary(nested(kBinaryMaxDepth + 1), "");
    CHECK(error.where == "byte " + std::to_string(treeAtOf(file) + 5 * kBinaryMaxDepth));
}

TEST_CASE("binary: another signature is an unknown format", "[io][binary]")
{
    CHECK_FALSE(hasBinarySignature("{\"format\": \"femapp\"}"));
    CHECK(errorOf("{\"format\": \"femapp\"}").kind == BinaryError::Kind::UnknownFormat);
    CHECK(errorOf("").kind == BinaryError::Kind::UnknownFormat);

    std::string file = encodeBinary(everyTag(), "femapp");
    file[1] = 'f';
    CHECK(errorOf(file).kind == BinaryError::Kind::UnknownFormat);
}

TEST_CASE("binary: a truncated file is corrupted wherever it is cut", "[io][binary]")
{
    const std::string file = encodeBinary(everyTag(), "femapp 0.2.0");
    for (std::size_t point = 0; point < 40; ++point) {
        // From just after the signature to the last byte.
        const std::size_t size = 8 + point * (file.size() - 9) / 39;
        INFO("cut at " << size << " of " << file.size());
        REQUIRE(size < file.size());
        const BinaryError error = errorOf(std::string_view(file).substr(0, size));
        CHECK(error.kind == BinaryError::Kind::Corrupted);
    }
    CHECK_THAT(errorOf(std::string_view(file).substr(0, file.size() - 8)).detail,
               StartsWith("truncated"));
}

TEST_CASE("binary: a changed byte is caught by the CRC of its part", "[io][binary]")
{
    const std::string file = encodeBinary(everyTag(), "femapp 0.2.0");
    const std::size_t header = headerSizeOf(file);

    const auto flipped = [&](std::size_t at) {
        std::string copy = file;
        copy[at] = static_cast<char>(copy[at] ^ 0x10);
        return errorOf(copy);
    };

    SECTION("the header, in its fields, its text or its CRC")
    {
        for (const std::size_t at : {kVersionAt, kTreeSizeAt, std::size_t{41}, header - 1}) {
            INFO("byte " << at);
            const BinaryError error = flipped(at);
            CHECK(error.kind == BinaryError::Kind::Corrupted);
            CHECK_THAT(error.detail, StartsWith("header:"));
        }
    }
    SECTION("the tree")
    {
        const BinaryError error = flipped(header + 10);
        CHECK(error.kind == BinaryError::Kind::Corrupted);
        CHECK(error.detail == "tree: the CRC does not match");
        CHECK(error.where == "byte " + std::to_string(header));
    }
    SECTION("the blobs")
    {
        const BinaryError error = flipped(file.size() - 9);
        CHECK(error.kind == BinaryError::Kind::Corrupted);
        CHECK(error.detail == "blobs: the CRC does not match");
        CHECK(error.where == "byte " + std::to_string(blobsAtOf(file)));
    }
    SECTION("bytes appended after the blobs")
    {
        const BinaryError error = errorOf(file + std::string(8, '\0'));
        CHECK(error.kind == BinaryError::Kind::Corrupted);
        CHECK(error.where == "byte " + std::to_string(file.size()));
    }
}

TEST_CASE("binary: a malformed tree with the right CRC is refused at its byte", "[io][binary]")
{
    SECTION("an unknown tag")
    {
        std::string file = encodeBinary(Json::array({nullptr}), "");
        // The array tag, its count, then the element's tag.
        const std::size_t at = treeAtOf(file) + 5;
        file[at] = 10;
        refreshCrcs(file);
        const BinaryError error = errorOf(file);
        CHECK(error.kind == BinaryError::Kind::Corrupted);
        CHECK(error.detail == "tree: unknown tag 10");
        CHECK(error.where == "byte " + std::to_string(at));
    }
    SECTION("a count past the end of the tree")
    {
        std::string file = encodeBinary(Json::array({nullptr}), "");
        store(file, treeAtOf(file) + 1, 1000, 4);
        refreshCrcs(file);
        CHECK_THAT(errorOf(file).detail, ContainsSubstring("past the end of the tree"));
    }
    SECTION("the same key twice")
    {
        std::string file = encodeBinary(Json::object({{"a", 1}, {"b", 2}}), "");
        const std::size_t b = file.find('b', treeAtOf(file));
        file[b] = 'a';
        refreshCrcs(file);
        const BinaryError error = errorOf(file);
        CHECK(error.detail == "tree: the key \"a\" twice");
        CHECK(error.where == "byte " + std::to_string(b - 4));
    }

    // A blob node: tag, type, count, offset.
    std::string file = encodeBinary(Json::array({blobOf<std::int32_t>({1, 2, 3})}), "");
    const std::size_t blobAt = treeAtOf(file) + 5;
    REQUIRE(file[blobAt] == 9);
    const auto blobsSize = static_cast<std::size_t>(load(file, kBlobsSizeAt, 8));
    REQUIRE(blobsSize == 16);

    SECTION("a blob outside the blobs")
    {
        store(file, blobAt + 10, blobsSize, 8);
        refreshCrcs(file);
        const BinaryError error = errorOf(file);
        CHECK_THAT(error.detail, ContainsSubstring("outside the blobs"));
        CHECK(error.where == "byte " + std::to_string(blobAt));
    }
    SECTION("a blob longer than the blobs")
    {
        store(file, blobAt + 2, 5, 8);
        refreshCrcs(file);
        CHECK_THAT(errorOf(file).detail, ContainsSubstring("outside the blobs"));
    }
    SECTION("a blob not aligned to 8")
    {
        store(file, blobAt + 10, 4, 8);
        refreshCrcs(file);
        CHECK_THAT(errorOf(file).detail, ContainsSubstring("not aligned to 8"));
    }
    SECTION("an unknown blob type")
    {
        file[blobAt + 1] = 6;
        refreshCrcs(file);
        CHECK(errorOf(file).detail == "tree: unknown blob type 6");
    }
}

TEST_CASE("binary: a newer version with the right CRC is a newer format", "[io][binary]")
{
    std::string file = encodeBinary(everyTag(), "femapp 9.0");
    store(file, kVersionAt, kBinaryFormatVersion + 1, 4);
    refreshCrcs(file);
    const BinaryError error = errorOf(file);
    CHECK(error.kind == BinaryError::Kind::NewerFormat);
    CHECK(error.version == kBinaryFormatVersion + 1);

    store(file, kVersionAt, 0, 4);
    refreshCrcs(file);
    CHECK(errorOf(file).kind == BinaryError::Kind::Corrupted);
}
