#pragma once

namespace fem::platform {

// REQ-038-03: whether the processor and the operating system run AVX2 and FMA
// instructions. Asked once.
[[nodiscard]] bool hasAvx2Fma() noexcept;

} // namespace fem::platform
