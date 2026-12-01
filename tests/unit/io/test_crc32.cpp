// Feature 014 (T09): the CRC32 of the binary project file (design §5.1.2):
// REQ-014-04 (each part of the file carries a CRC32 that is checked on open).

#include "crc32.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

using fem::io::detail::crc32;

namespace {

// The plain bit-by-bit definition, as the reference.
std::uint32_t crc32Bitwise(std::span<const std::uint8_t> bytes)
{
    std::uint32_t crc = 0xFFFFFFFFU;
    for (const std::uint8_t byte : bytes) {
        crc ^= byte;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1U) != 0 ? (crc >> 1) ^ 0xEDB88320U : crc >> 1;
        }
    }
    return ~crc;
}

std::vector<std::uint8_t> pseudoRandomBytes(std::size_t count)
{
    std::vector<std::uint8_t> bytes(count);
    std::uint32_t state = 0x12345678U;
    for (auto& byte : bytes) {
        state = state * 1664525U + 1013904223U;
        byte = static_cast<std::uint8_t>(state >> 24);
    }
    return bytes;
}

std::span<const std::uint8_t> asBytes(std::string_view text)
{
    return {reinterpret_cast<const std::uint8_t*>(text.data()), text.size()};
}

} // namespace

TEST_CASE("crc32 gives the reference value of zlib and PNG", "[io][crc32]")
{
    CHECK(crc32(asBytes("123456789")) == 0xCBF43926U);
    CHECK(crc32({}) == 0U);
    CHECK(crc32(asBytes("The quick brown fox jumps over the lazy dog")) == 0x414FA339U);
}

TEST_CASE("crc32 equals the bitwise definition for every size and alignment", "[io][crc32]")
{
    const std::vector<std::uint8_t> bytes = pseudoRandomBytes(64);
    for (std::size_t offset = 0; offset < 8; ++offset) {
        for (std::size_t size = 0; size <= 17; ++size) {
            const std::span<const std::uint8_t> part(bytes.data() + offset, size);
            INFO("offset " << offset << ", size " << size);
            CHECK(crc32(part) == crc32Bitwise(part));
        }
    }
}

TEST_CASE("crc32 continued over pieces equals the whole", "[io][crc32]")
{
    const std::vector<std::uint8_t> bytes = pseudoRandomBytes(1U << 20U);
    const std::span<const std::uint8_t> all(bytes);
    const std::uint32_t whole = crc32(all);
    CHECK(whole == crc32Bitwise(all));

    // Pieces of uneven sizes, so the cuts fall at every alignment.
    std::uint32_t crc = 0;
    std::size_t at = 0;
    std::size_t piece = 1;
    while (at < all.size()) {
        const std::size_t size = std::min(piece, all.size() - at);
        crc = crc32(all.subspan(at, size), crc);
        at += size;
        piece = piece * 3 + 1;
        if (piece > 70000) {
            piece = 5;
        }
    }
    CHECK(crc == whole);
}
