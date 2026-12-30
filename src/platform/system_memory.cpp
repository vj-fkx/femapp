#include <fem/platform/system_memory.hpp>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__APPLE__)
#include <mach/mach.h>
#else
#include <fstream>
#include <string>
#endif

namespace fem::platform {

std::uint64_t availableMemory() noexcept
{
#if defined(_WIN32)
    MEMORYSTATUSEX status{};
    status.dwLength = sizeof(status);
    return GlobalMemoryStatusEx(&status) != 0 ? status.ullAvailPhys : 0;
#elif defined(__APPLE__)
    vm_statistics64_data_t stats{};
    mach_msg_type_number_t count = HOST_VM_INFO64_COUNT;
    vm_size_t page = 0;
    const mach_port_t host = mach_host_self();
    if (host_page_size(host, &page) != KERN_SUCCESS ||
        host_statistics64(host, HOST_VM_INFO64, reinterpret_cast<host_info64_t>(&stats), &count) !=
            KERN_SUCCESS) {
        return 0;
    }
    return (std::uint64_t{stats.free_count} + stats.inactive_count) * page;
#else
    try {
        std::ifstream info("/proc/meminfo");
        std::string key;
        std::uint64_t kilobytes = 0;
        std::string unit;
        while (info >> key >> kilobytes) {
            if (key == "MemAvailable:") {
                return kilobytes * 1024;
            }
            std::getline(info, unit);
        }
    } catch (...) {
        return 0;
    }
    return 0;
#endif
}

} // namespace fem::platform
