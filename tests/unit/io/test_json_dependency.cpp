// Feature 014 (T01, ADR 0012): the io module links nlohmann/json, and its
// doubles go to text and back without loss (design 014 §5.1).

#include <catch2/catch_test_macros.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <string>

TEST_CASE("the io module has nlohmann/json", "[io][json]")
{
    const double value = std::nextafter(0.1, 1.0); // not the shortest decimal
    const nlohmann::json written = {{"formatVersion", 1}, {"value", value}};
    const std::string text = written.dump();
    const nlohmann::json read = nlohmann::json::parse(text);
    CHECK(read.at("formatVersion").get<int>() == 1);
    // Exact on purpose: the project file must not lose a bit (REQ-014-04).
    CHECK(read.at("value").get<double>() == value);
}
