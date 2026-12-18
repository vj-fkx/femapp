// Feature 020, T27 (NFR-020-02): libFuzzer over the DXF reader, with
// AddressSanitizer; built with clang when FEMAPP_FUZZ is on. The corpus is
// tests/data/dxf. In CI: fuzz_dxf -max_total_time=300 <a copy of the corpus>

#include <fem/io/dxf.hpp>

#include <cstddef>
#include <cstdint>
#include <string_view>

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size)
{
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): the bytes as text.
    const std::string_view text(reinterpret_cast<const char*>(data), size);
    static_cast<void>(fem::io::parseDxf(text, 1e-3));
    return 0;
}
