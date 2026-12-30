#include <fem/platform/cpu_features.hpp>
#include <fem/platform/system_memory.hpp>

#include <catch2/catch_test_macros.hpp>

TEST_CASE("REQ-038-09: the system tells how much memory is available", "[platform]")
{
    const auto bytes = fem::platform::availableMemory();
    CHECK(bytes > (std::uint64_t{1} << 20U));
    CHECK(bytes < (std::uint64_t{1} << 50U));
}

TEST_CASE("REQ-038-03: the processor features do not change between calls", "[platform]")
{
    CHECK(fem::platform::hasAvx2Fma() == fem::platform::hasAvx2Fma());
}
