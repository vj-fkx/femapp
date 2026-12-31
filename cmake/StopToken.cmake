# std::stop_token and std::jthread are complete in LLVM's libc++ before version
# 20 (the default Xcode of macOS 15), but hidden as experimental. They live in
# the headers only, so the macro behind -fexperimental-library is enough: the
# flag itself also links libc++experimental, which Apple does not ship.
include(CheckCXXSourceCompiles)

set(_femapp_stop_token_source "
#include <stop_token>
#include <thread>
int main()
{
    std::jthread worker([](std::stop_token stop) { (void)stop.stop_requested(); });
    return 0;
}
")

check_cxx_source_compiles("${_femapp_stop_token_source}" FEMAPP_HAS_STOP_TOKEN)
if(NOT FEMAPP_HAS_STOP_TOKEN)
    set(CMAKE_REQUIRED_DEFINITIONS -D_LIBCPP_ENABLE_EXPERIMENTAL)
    check_cxx_source_compiles("${_femapp_stop_token_source}"
        FEMAPP_HAS_EXPERIMENTAL_STOP_TOKEN)
    unset(CMAKE_REQUIRED_DEFINITIONS)
    if(NOT FEMAPP_HAS_EXPERIMENTAL_STOP_TOKEN)
        message(FATAL_ERROR
            "The C++ standard library has no std::stop_token and std::jthread. "
            "Use a newer compiler (on macOS, Xcode 16 or newer).")
    endif()
    add_compile_definitions(_LIBCPP_ENABLE_EXPERIMENTAL)
endif()
unset(_femapp_stop_token_source)
