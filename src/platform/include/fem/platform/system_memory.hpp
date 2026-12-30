#pragma once

#include <cstdint>

namespace fem::platform {

// REQ-038-09: the physical memory that can be taken now without swapping, in
// bytes; 0 when the system does not tell.
[[nodiscard]] std::uint64_t availableMemory() noexcept;

} // namespace fem::platform
