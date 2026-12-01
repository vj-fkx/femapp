// Feature 014 (T11): the readable project file (design §5.1.3): REQ-014-19
// (the same tree as indented JSON, blobs as arrays of numbers that read back
// to the same bits) and REQ-014-07 (a syntax error with its line and column).

#include "json_codec.hpp"
#include "text_format.hpp"
#include "tree_text.hpp"

#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <concepts>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <vector>

using fem::io::detail::Json;
using fem::io::detail::JsonReader;
using fem::io::detail::readText;
using fem::io::detail::writeBlob;
using fem::io::detail::writeText;
using fem::io::test::throughText;

namespace {

template <typename T>
Json blobOf(const std::vector<T>& values)
{
    return writeBlob(std::span<const T>(values));
}

template <typename T>
std::vector<T> blobBack(const Json& tree, const char* key)
{
    const auto value = JsonReader(tree).at(key);
    REQUIRE(value.has_value());
    const auto values = value->blob<T>();
    REQUIRE(values.has_value());
    return *values;
}

template <typename T>
std::vector<std::uint64_t> bitsOf(const std::vector<T>& values)
{
    std::vector<std::uint64_t> bits;
    for (const T value : values) {
        if constexpr (std::same_as<T, double>) {
            bits.push_back(std::bit_cast<std::uint64_t>(value));
        } else {
            bits.push_back(static_cast<std::uint64_t>(value));
        }
    }
    return bits;
}

} // namespace

TEST_CASE("text: a small tree is written character by character as designed", "[io][text]")
{
    const double inf = std::numeric_limits<double>::infinity();
    Json tree = Json::object();
    tree["b"] = blobOf<std::int32_t>({1, 2, 3, 4, 5, 6, 7, 8, 9, 10});
    tree["a"] = Json::array({true, nullptr, "x\"y"});
    tree["e"] = Json::object();
    tree["f"] = blobOf<double>({0.5, inf, -inf, std::numeric_limits<double>::quiet_NaN(), 6.0});
    tree["g"] = blobOf<std::uint8_t>({});
    tree["n"] = -3;
    tree["o"] = Json::object({{"k", blobOf<std::uint64_t>({1, 2, 3, 4, 5, 6, 7, 8, 9})}});
    tree["u"] = 1e20;

    const std::string expected = "{\n"
                                 "  \"a\": [\n"
                                 "    true,\n"
                                 "    null,\n"
                                 "    \"x\\\"y\"\n"
                                 "  ],\n"
                                 "  \"b\": [1, 2, 3, 4, 5, 6, 7, 8,\n"
                                 "    9, 10],\n"
                                 "  \"e\": {},\n"
                                 "  \"f\": [0.5, \"inf\", \"-inf\", \"nan\", 6.0],\n"
                                 "  \"g\": [],\n"
                                 "  \"n\": -3,\n"
                                 "  \"o\": {\n"
                                 "    \"k\": [1, 2, 3, 4, 5, 6, 7, 8,\n"
                                 "      9]\n"
                                 "  },\n"
                                 "  \"u\": 1e+20\n"
                                 "}\n";
    CHECK(writeText(tree) == expected);
}

TEST_CASE("text: blobs of every type come back as arrays with the same bits", "[io][text]")
{
    const std::vector<double> doubles{0.1,
                                      -0.0,
                                      1.0 / 3.0,
                                      std::numeric_limits<double>::denorm_min(),
                                      std::numeric_limits<double>::max(),
                                      -std::numeric_limits<double>::infinity(),
                                      std::numeric_limits<double>::infinity(),
                                      std::numeric_limits<double>::quiet_NaN(),
                                      6.0,
                                      -1e-300};
    const std::vector<std::int32_t> i32{std::numeric_limits<std::int32_t>::min(), -1, 0,
                                        std::numeric_limits<std::int32_t>::max()};
    const std::vector<std::int64_t> i64{std::numeric_limits<std::int64_t>::min(), 0,
                                        std::numeric_limits<std::int64_t>::max()};
    const std::vector<std::uint64_t> u64{0, std::numeric_limits<std::uint64_t>::max()};
    const std::vector<std::uint8_t> u8{0, 7, 255};

    Json tree = Json::object();
    tree["f64"] = blobOf(doubles);
    tree["i32"] = blobOf(i32);
    tree["i64"] = blobOf(i64);
    tree["u64"] = blobOf(u64);
    tree["u8"] = blobOf(u8);
    tree["empty"] = blobOf<double>({});
    tree["scalars"] = Json::object({{"text", "viga \xC3\xA0 dire\xC3\xA7\xC3\xA3o"},
                                    {"x", 0.1},
                                    {"i", -5},
                                    {"list", Json::array({1, 2.5, false})}});

    const auto read = readText(writeText(tree));
    REQUIRE(read.has_value());
    // The same tree as the shared test helper gives: blobs as arrays.
    CHECK(read->dump() == throughText(tree).dump());

    CHECK(bitsOf(blobBack<double>(*read, "f64")) == bitsOf(doubles));
    CHECK(blobBack<std::int32_t>(*read, "i32") == i32);
    CHECK(blobBack<std::int64_t>(*read, "i64") == i64);
    CHECK(blobBack<std::uint64_t>(*read, "u64") == u64);
    CHECK(blobBack<std::uint8_t>(*read, "u8") == u8);
    CHECK(blobBack<double>(*read, "empty").empty());
    CHECK(read->at("scalars") == tree.at("scalars"));
}

TEST_CASE("text: a syntax error says its line and column", "[io][text]")
{
    SECTION("a bare word")
    {
        const auto read = readText("{\n  \"a\": 1,\n  oops\n}");
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().line == 3);
        CHECK(read.error().column == 3);
        CHECK_FALSE(read.error().detail.empty());
    }
    SECTION("a missing comma")
    {
        const auto read = readText("[\n  1\n  2\n]");
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().line == 3);
        CHECK(read.error().column == 3);
    }
    SECTION("the end of the text")
    {
        const auto read = readText("{\n  \"a\": [1,");
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().line == 2);
    }
    SECTION("an empty text")
    {
        const auto read = readText("");
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().line == 1);
        CHECK(read.error().column == 1);
    }
}
