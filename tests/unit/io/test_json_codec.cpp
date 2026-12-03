// Feature 014 (T04, T08): the codec of the project tree (design §5.1.1):
// REQ-014-04 and 19 (blobs as binary nodes or arrays of numbers, non-finite
// numbers, names) and REQ-014-07 (every error with its JSON pointer).

#include "checked.hpp"
#include "json_codec.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <array>
#include <bit>
#include <cmath>
#include <concepts>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <utility>
#include <vector>

using fem::io::detail::CodecError;
using fem::io::detail::decodeBase64;
using fem::io::detail::encodeBase64;
using fem::io::detail::Json;
using fem::io::detail::JsonReader;
using fem::io::detail::writeBlob;
using fem::io::detail::writeEnum;
using fem::io::detail::writeNumber;
using fem::io::detail::writeVariant;

using fem::io::test::checked;

namespace {

enum class Shape : std::uint8_t { Circle, Square, Triangle };

} // namespace

template <>
struct fem::io::detail::EnumNames<Shape>
{
    static constexpr std::array kNames{std::pair{Shape::Circle, "Circle"},
                                       std::pair{Shape::Square, "Square"},
                                       std::pair{Shape::Triangle, "Triangle"}};
};

namespace {

// Written to text and parsed back, as a file would be.
Json throughText(const Json& value)
{
    return Json::parse(value.dump());
}

// The blob as the text format writes it: an array of numbers, with the
// non-finite doubles as strings, parsed back.
template <typename T>
Json asText(const std::vector<T>& values)
{
    Json array = Json::array();
    for (const T value : values) {
        if constexpr (std::same_as<T, double>) {
            array.push_back(writeNumber(value));
        } else {
            array.push_back(value);
        }
    }
    return throughText(array);
}

// Read back from the binary node and from the array of numbers.
template <typename T>
std::pair<std::vector<T>, std::vector<T>> roundTrip(const std::vector<T>& values)
{
    const Json binary = writeBlob<T>(values);
    const auto fromBinary = JsonReader(binary).blob<T>(values.size());
    REQUIRE(fromBinary.has_value());
    const Json text = asText(values);
    const auto fromText = JsonReader(text).blob<T>(values.size());
    REQUIRE(fromText.has_value());
    return {*fromBinary, *fromText};
}

std::uint64_t bitsOf(double value)
{
    return std::bit_cast<std::uint64_t>(value);
}

} // namespace

TEST_CASE("base64 matches the RFC 4648 vectors", "[io][json][project]")
{
    const std::array<std::pair<std::string, std::string>, 7> vectors{{{"", ""},
                                                                      {"f", "Zg=="},
                                                                      {"fo", "Zm8="},
                                                                      {"foo", "Zm9v"},
                                                                      {"foob", "Zm9vYg=="},
                                                                      {"fooba", "Zm9vYmE="},
                                                                      {"foobar", "Zm9vYmFy"}}};
    for (const auto& [plain, encoded] : vectors) {
        const std::vector<std::uint8_t> bytes(plain.begin(), plain.end());
        CHECK(encodeBase64(bytes) == encoded);
        const auto decoded = decodeBase64(encoded);
        REQUIRE(decoded.has_value());
        CHECK(checked(decoded) == bytes);
    }
}

TEST_CASE("base64 goes back and forth for every byte and length", "[io][json][project]")
{
    for (std::size_t length = 0; length < 260; ++length) {
        std::vector<std::uint8_t> bytes(length);
        for (std::size_t i = 0; i < length; ++i) {
            bytes[i] = static_cast<std::uint8_t>((i * 37 + length) & 0xFF);
        }
        const auto decoded = decodeBase64(encodeBase64(bytes));
        REQUIRE(decoded.has_value());
        CHECK(checked(decoded) == bytes);
    }
}

TEST_CASE("invalid base64 is rejected", "[io][json][project]")
{
    const auto text = GENERATE(as<std::string>{}, "Zg=", "Zm9", "Zm9v!", "Zm9*", "Zm 9v",
                               "Z===", "====", "Zg==Zm9v", "Zm=v", "Zh==", "Zm9=", "Zm9vYg=a");
    INFO(text);
    CHECK_FALSE(decodeBase64(text).has_value());
}

TEST_CASE("blobs of every type go back bit for bit", "[io][json][project]")
{
    // Sizes 0 to 3 mod 3 in bytes for each element size.
    for (std::size_t count = 0; count < 7; ++count) {
        std::vector<double> doubles;
        std::vector<std::int32_t> i32;
        std::vector<std::int64_t> i64;
        std::vector<std::uint64_t> u64;
        std::vector<std::uint8_t> u8;
        for (std::size_t i = 0; i < count; ++i) {
            doubles.push_back(std::nextafter(0.1 * static_cast<double>(i), 1e9) - 3.0);
            i32.push_back(std::numeric_limits<std::int32_t>::min() + static_cast<std::int32_t>(i));
            i64.push_back(-static_cast<std::int64_t>(i) * 0x0102030405060708LL);
            u64.push_back(std::numeric_limits<std::uint64_t>::max() - i);
            u8.push_back(static_cast<std::uint8_t>(250 + i));
        }
        CHECK(roundTrip(i32) == std::pair{i32, i32});
        CHECK(roundTrip(i64) == std::pair{i64, i64});
        CHECK(roundTrip(u64) == std::pair{u64, u64});
        CHECK(roundTrip(u8) == std::pair{u8, u8});
        const auto [fromBinary, fromText] = roundTrip(doubles);
        REQUIRE(fromBinary.size() == doubles.size());
        REQUIRE(fromText.size() == doubles.size());
        for (std::size_t i = 0; i < count; ++i) {
            CHECK(bitsOf(fromBinary[i]) == bitsOf(doubles[i]));
            CHECK(bitsOf(fromText[i]) == bitsOf(doubles[i]));
        }
    }

    // Non-finite values, -0 and a denormal keep their bits; in text, NaN goes
    // as "nan" and comes back as the quiet NaN.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const std::vector<double> special{std::numeric_limits<double>::infinity(),
                                      -std::numeric_limits<double>::infinity(), nan, -0.0,
                                      std::numeric_limits<double>::denorm_min()};
    const auto [fromBinary, fromText] = roundTrip(special);
    REQUIRE(fromBinary.size() == special.size());
    REQUIRE(fromText.size() == special.size());
    for (std::size_t i = 0; i < special.size(); ++i) {
        CHECK(bitsOf(fromBinary[i]) == bitsOf(special[i]));
        CHECK(bitsOf(fromText[i]) == bitsOf(special[i]));
    }
}

TEST_CASE("blobs are binary nodes in little-endian with the type in the subtype",
          "[io][json][project]")
{
    const std::vector<std::int32_t> values{0x01020304};
    const Json blob = writeBlob<std::int32_t>(values);
    REQUIRE(blob.is_binary());
    CHECK(std::vector<std::uint8_t>(blob.get_binary()) == std::vector<std::uint8_t>{4, 3, 2, 1});
    REQUIRE(blob.get_binary().has_subtype());
    CHECK(blob.get_binary().subtype() == 2);
    CHECK(writeBlob<double>(std::vector<double>{}).get_binary().subtype() == 1);
    CHECK(writeBlob<std::int64_t>(std::vector<std::int64_t>{}).get_binary().subtype() == 3);
    CHECK(writeBlob<std::uint64_t>(std::vector<std::uint64_t>{}).get_binary().subtype() == 4);
    CHECK(writeBlob<std::uint8_t>(std::vector<std::uint8_t>{}).get_binary().subtype() == 5);
}

TEST_CASE("a blob with the wrong type, count or data is rejected", "[io][json][project]")
{
    const std::vector<double> values{1.0, 2.0, 3.0};
    const Json document{{"data", writeBlob<double>(values)}};
    const auto data = JsonReader(document).at("data");
    REQUIRE(data.has_value());

    const auto failure = [](const Json& changed, auto read) {
        const auto value = JsonReader(changed).at("data");
        REQUIRE(value.has_value());
        const auto result = read(*value);
        REQUIRE_FALSE(result.has_value());
        return result.error();
    };

    SECTION("another element type")
    {
        const auto read = data->blob<std::int64_t>();
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().kind == CodecError::Kind::InvalidBlob);
        CHECK(read.error().where == "/data");
    }
    SECTION("a count other than the expected one")
    {
        const auto read = data->blob<double>(4);
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().kind == CodecError::Kind::InvalidBlob);
        CHECK(read.error().where == "/data");
    }
    SECTION("a size that is not a whole number of values")
    {
        Json changed = document;
        changed["data"].get_binary().pop_back();
        const CodecError error =
            failure(changed, [](const JsonReader& r) { return r.blob<double>(); });
        CHECK(error.kind == CodecError::Kind::InvalidBlob);
        CHECK(error.where == "/data");
    }
    SECTION("an unknown or missing subtype")
    {
        Json changed = document;
        changed["data"].get_binary().set_subtype(9);
        CHECK(failure(changed, [](const JsonReader& r) { return r.blob<double>(); }).kind ==
              CodecError::Kind::InvalidBlob);
        changed["data"].get_binary().clear_subtype();
        CHECK(failure(changed, [](const JsonReader& r) { return r.blob<double>(); }).kind ==
              CodecError::Kind::InvalidBlob);
    }
    SECTION("not a blob")
    {
        const Json changed{{"data", "1, 2, 3"}};
        const CodecError error =
            failure(changed, [](const JsonReader& r) { return r.blob<double>(); });
        CHECK(error.kind == CodecError::Kind::WrongType);
        CHECK(error.where == "/data");
    }
    SECTION("an array of another count")
    {
        const Json changed{{"data", asText(std::vector<double>{1.0, 2.0})}};
        const CodecError error =
            failure(changed, [](const JsonReader& r) { return r.blob<double>(3); });
        CHECK(error.kind == CodecError::Kind::InvalidBlob);
        CHECK(error.where == "/data");
    }
    SECTION("an array element that is not a number of the type")
    {
        const Json text = throughText(Json{{"data", Json::array({1, 2.5, 3})}});
        const CodecError error =
            failure(text, [](const JsonReader& r) { return r.blob<std::int32_t>(); });
        CHECK(error.kind == CodecError::Kind::InvalidBlob);
        CHECK(error.where == "/data/1");

        const Json negative = throughText(Json{{"data", Json::array({1, -2})}});
        CHECK(failure(negative, [](const JsonReader& r) {
                  return r.blob<std::uint64_t>();
              }).where == "/data/1");

        const Json word = throughText(Json{{"data", Json::array({1.0, "infinity"})}});
        CHECK(failure(word, [](const JsonReader& r) { return r.blob<double>(); }).where ==
              "/data/1");

        const Json big = throughText(Json{{"data", Json::array({300})}});
        CHECK(failure(big, [](const JsonReader& r) { return r.blob<std::uint8_t>(); }).kind ==
              CodecError::Kind::InvalidBlob);
    }
}

TEST_CASE("numbers go back bit for bit, non-finite ones as strings", "[io][json][project]")
{
    const double inf = std::numeric_limits<double>::infinity();
    CHECK(writeNumber(inf) == "inf");
    CHECK(writeNumber(-inf) == "-inf");
    CHECK(writeNumber(std::nan("")) == "nan");

    const std::vector<double> values{
        0.1, std::nextafter(0.1, 1.0), -0.0, 1e308, std::numeric_limits<double>::denorm_min(),
        6.0, -123456789.123456789,     inf,  -inf};
    for (const double value : values) {
        const Json text = throughText(Json::array({writeNumber(value)}));
        const auto read = JsonReader(text).at(std::size_t{0}).and_then([](const JsonReader& r) {
            return r.number();
        });
        REQUIRE(read.has_value());
        CHECK(std::bit_cast<std::uint64_t>(*read) == std::bit_cast<std::uint64_t>(value));
    }
    const Json nan = throughText(Json{{"x", writeNumber(std::nan(""))}});
    const auto readNan = JsonReader(nan).at("x")->number();
    REQUIRE(readNan.has_value());
    CHECK(std::isnan(*readNan));

    const Json wrong{{"x", "infinity"}};
    const auto read = JsonReader(wrong).at("x")->number();
    REQUIRE_FALSE(read.has_value());
    CHECK(read.error().kind == CodecError::Kind::WrongType);
    CHECK(read.error().where == "/x");
}

TEST_CASE("integers are range checked", "[io][json][project]")
{
    const Json document{{"big", std::numeric_limits<std::uint64_t>::max()},
                        {"negative", -5},
                        {"small", 7},
                        {"real", 7.5}};
    const JsonReader root(document);
    CHECK(root.at("big")->integer<std::uint64_t>().value() ==
          std::numeric_limits<std::uint64_t>::max());
    CHECK_FALSE(root.at("big")->integer<std::int64_t>().has_value());
    CHECK(root.at("negative")->integer<std::int32_t>().value() == -5);
    CHECK_FALSE(root.at("negative")->integer<std::uint32_t>().has_value());
    CHECK(root.at("small")->integer<std::uint8_t>().value() == 7);
    CHECK(root.at("small")->integer<std::int64_t>().value() == 7);
    const auto real = root.at("real")->integer<int>();
    REQUIRE_FALSE(real.has_value());
    CHECK(real.error().kind == CodecError::Kind::WrongType);
    CHECK(real.error().where == "/real");
}

TEST_CASE("enumerations go by name", "[io][json][project]")
{
    CHECK(writeEnum(Shape::Square) == "Square");
    const Json document{{"shape", writeEnum(Shape::Triangle)}, {"other", "Hexagon"}};
    const JsonReader root(document);
    CHECK(root.at("shape")->enumeration<Shape>().value() == Shape::Triangle);
    const auto unknown = root.at("other")->enumeration<Shape>();
    REQUIRE_FALSE(unknown.has_value());
    CHECK(unknown.error().kind == CodecError::Kind::WrongType);
    CHECK(unknown.error().where == "/other");
}

TEST_CASE("variants are single-key objects", "[io][json][project]")
{
    const Json line = writeVariant("line", Json{{"start", 1}});
    CHECK(line == Json{{"line", {{"start", 1}}}});

    const Json document{{"entities", Json::array({line, Json{{"a", 1}, {"b", 2}}, 3})}};
    const auto entities = JsonReader(document).at("entities");
    REQUIRE(entities.has_value());
    const auto first = entities->at(std::size_t{0})->variant();
    REQUIRE(first.has_value());
    CHECK(first->first == "line");
    CHECK(first->second.pointer() == "/entities/0/line");
    CHECK(first->second.at("start")->integer<int>().value() == 1);

    for (const std::size_t index : {std::size_t{1}, std::size_t{2}}) {
        const auto wrong = entities->at(index)->variant();
        REQUIRE_FALSE(wrong.has_value());
        CHECK(wrong.error().kind == CodecError::Kind::WrongType);
        CHECK(wrong.error().where == "/entities/" + std::to_string(index));
    }
}

TEST_CASE("errors carry the JSON pointer of the value", "[io][json][project]")
{
    const Json document{{"results", Json::array({Json::object(), Json{{"a/b~c", true}}})}};
    const JsonReader root(document);

    const auto missing = root.at("results")->at(std::size_t{0})->at("data");
    REQUIRE_FALSE(missing.has_value());
    CHECK(missing.error().kind == CodecError::Kind::MissingField);
    CHECK(missing.error().where == "/results/0/data");

    const auto beyond = root.at("results")->at(std::size_t{5});
    REQUIRE_FALSE(beyond.has_value());
    CHECK(beyond.error().kind == CodecError::Kind::MissingField);
    CHECK(beyond.error().where == "/results/5");

    const auto escaped = root.at("results")->at(std::size_t{1})->at("a/b~c");
    REQUIRE(escaped.has_value());
    CHECK(escaped->pointer() == "/results/1/a~1b~0c");
    const auto notString = escaped->string();
    REQUIRE_FALSE(notString.has_value());
    CHECK(notString.error().kind == CodecError::Kind::WrongType);
    CHECK(notString.error().where == "/results/1/a~1b~0c");

    const auto notObject = root.at("results")->at("x");
    REQUIRE_FALSE(notObject.has_value());
    CHECK(notObject.error().kind == CodecError::Kind::WrongType);
    CHECK(notObject.error().where == "/results");

    const auto elements = root.at("results")->elements();
    REQUIRE(elements.has_value());
    REQUIRE(elements->size() == 2);
    CHECK((*elements)[1].pointer() == "/results/1");
    CHECK_FALSE(root.at("results")->at(std::size_t{0})->size().has_value());
}
