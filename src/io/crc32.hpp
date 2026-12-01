#pragma once

// Feature 014 (T09): the CRC32 of the binary project file (design §5.1.2,
// ADR 0013): the polynomial of zlib and PNG (reflected 0xEDB88320), computed
// eight bytes at a time with tables built at compile time.

#include <cstdint>
#include <span>

namespace fem::io::detail {

// The CRC32 of `bytes`. Passing the result of an earlier call as `crc`
// continues it: crc32(b, crc32(a)) equals the CRC32 of a followed by b.
[[nodiscard]] std::uint32_t crc32(std::span<const std::uint8_t> bytes, std::uint32_t crc = 0);

} // namespace fem::io::detail
