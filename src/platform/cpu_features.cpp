#include <fem/platform/cpu_features.hpp>

#if defined(_MSC_VER) && defined(_M_X64)
#include <immintrin.h>
#include <intrin.h>

#include <array>
#endif

namespace fem::platform {

namespace {

bool detect() noexcept
{
#if defined(_MSC_VER) && defined(_M_X64)
    std::array<int, 4> info{};
    __cpuid(info.data(), 0);
    if (info[0] < 7) {
        return false;
    }
    __cpuid(info.data(), 1);
    constexpr int kFma = 1 << 12;
    constexpr int kOsSavesState = 1 << 27;
    constexpr int kAvx = 1 << 28;
    constexpr int kNeeded = kFma | kOsSavesState | kAvx;
    if ((info[2] & kNeeded) != kNeeded) {
        return false;
    }
    // The system keeps the wide registers between threads.
    if ((_xgetbv(0) & 0x6U) != 0x6U) {
        return false;
    }
    __cpuidex(info.data(), 7, 0);
    constexpr int kAvx2 = 1 << 5;
    return (info[1] & kAvx2) != 0;
#elif defined(__x86_64__)
    return __builtin_cpu_supports("avx2") != 0 && __builtin_cpu_supports("fma") != 0;
#else
    return false;
#endif
}

} // namespace

bool hasAvx2Fma() noexcept
{
    static const bool has = detect();
    return has;
}

} // namespace fem::platform
