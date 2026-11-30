// Feature 014 (T04): the codec of the project file (design §5.1):
// REQ-014-04 (blobs, non-finite numbers, names) and REQ-014-07 (every
// error with its JSON pointer).

#include "json_codec.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <array>
#include <bit>
#include <cmath>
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

template <typename T>
std::vector<T> roundTrip(const std::vector<T>& values)
{
    const Json text = throughText(writeBlob<T>(values));
    const auto read = JsonReader(text).blob<T>(values.size());
    REQUIRE(read.has_value());
    return *read;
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
        CHECK(*decoded == bytes);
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
        CHECK(*decoded == bytes);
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
        CHECK(roundTrip(i32) == i32);
        CHECK(roundTrip(i64) == i64);
        CHECK(roundTrip(u64) == u64);
        CHECK(roundTrip(u8) == u8);
        const auto readDoubles = roundTrip(doubles);
        REQUIRE(readDoubles.size() == doubles.size());
        for (std::size_t i = 0; i < count; ++i) {
            CHECK(std::bit_cast<std::uint64_t>(readDoubles[i]) ==
                  std::bit_cast<std::uint64_t>(doubles[i]));
        }
    }

    // Non-finite values, -0 and a denormal keep their bits inside blobs too.
    const std::vector<double> special{
        std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN(), -0.0, std::numeric_limits<double>::denorm_min()};
    const auto read = roundTrip(special);
    REQUIRE(read.size() == special.size());
    for (std::size_t i = 0; i < special.size(); ++i) {
        CHECK(std::bit_cast<std::uint64_t>(read[i]) == std::bit_cast<std::uint64_t>(special[i]));
    }
}

TEST_CASE("blobs are little-endian whatever the machine", "[io][json][project]")
{
    const std::vector<std::int32_t> values{0x01020304};
    const Json blob = writeBlob<std::int32_t>(values);
    CHECK(blob.at("type") == "i32");
    CHECK(blob.at("count") == 1);
    CHECK(blob.at("base64") == encodeBase64(std::vector<std::uint8_t>{4, 3, 2, 1}));
}

TEST_CASE("a blob with the wrong type, count or data is rejected", "[io][json][project]")
{
    const std::vector<double> values{1.0, 2.0, 3.0};
    const Json document{{"data", writeBlob<double>(values)}};
    const auto data = JsonReader(document).at("data");
    REQUIRE(data.has_value());

    SECTION("another element type")
    {
        const auto read = data->blob<std::int64_t>();
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().kind == CodecError::Kind::InvalidBlob);
        CHECK(read.error().where == "/data/type");
    }
    SECTION("a count other than the expected one")
    {
        const auto read = data->blob<double>(4);
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().kind == CodecError::Kind::InvalidBlob);
        CHECK(read.error().where == "/data/count");
    }
    SECTION("a count that does not match the data")
    {
        Json changed = document;
        changed["data"]["count"] = 2;
        const auto read = JsonReader(changed).at("data")->blob<double>();
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().kind == CodecError::Kind::InvalidBlob);
        CHECK(read.error().where == "/data/base64");
    }
    SECTION("a huge count")
    {
        Json changed = document;
        changed["data"]["count"] = std::numeric_limits<std::uint64_t>::max();
        const auto read = JsonReader(changed).at("data")->blob<double>();
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().kind == CodecError::Kind::InvalidBlob);
    }
    SECTION("invalid characters")
    {
        Json changed = document;
        auto text = changed["data"]["base64"].get<std::string>();
        text[5] = '#';
        changed["data"]["base64"] = text;
        const auto read = JsonReader(changed).at("data")->blob<double>();
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().kind == CodecError::Kind::InvalidBlob);
        CHECK(read.error().where == "/data/base64");
    }
    SECTION("a missing field")
    {
        Json changed = document;
        changed["data"].erase("base64");
        const auto read = JsonReader(changed).at("data")->blob<double>();
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().kind == CodecError::Kind::MissingField);
        CHECK(read.error().where == "/data/base64");
    }
    SECTION("a negative count")
    {
        Json changed = document;
        changed["data"]["count"] = -3;
        const auto read = JsonReader(changed).at("data")->blob<double>();
        REQUIRE_FALSE(read.has_value());
        CHECK(read.error().kind == CodecError::Kind::WrongType);
        CHECK(read.error().where == "/data/count");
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
