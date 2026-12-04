# Fails if a public header of geom includes an OpenCASCADE header.
#
# Usage: cmake -DFEMAPP_SOURCE_DIR=<repo root> -P CheckNoOcctInPublicHeaders.cmake
#
# REQ-015-16: the public headers of geom (src/geom/include) must not expose
# OpenCASCADE; its headers end in .hxx (and may come under opencascade/).

if(NOT FEMAPP_SOURCE_DIR)
    message(FATAL_ERROR "FEMAPP_SOURCE_DIR is not set")
endif()
get_filename_component(FEMAPP_SOURCE_DIR "${FEMAPP_SOURCE_DIR}" ABSOLUTE)

set(include_dir "${FEMAPP_SOURCE_DIR}/src/geom/include")
set(occt_include_regex
    "^[ \t]*#[ \t]*include[ \t]*[<\"]([^>\"]*[.]hxx|opencascade/[^>\"]*)[>\"]")

file(GLOB_RECURSE headers "${include_dir}/*.hpp" "${include_dir}/*.h" "${include_dir}/*.in")

set(violations "")
set(checked 0)

foreach(header IN LISTS headers)
    math(EXPR checked "${checked} + 1")

    # Split into lines without letting CMake list syntax mangle the text.
    file(READ "${header}" content)
    string(REPLACE ";" " " content "${content}")
    string(REPLACE "[" "(" content "${content}")
    string(REPLACE "]" ")" content "${content}")
    string(REPLACE "\r" "" content "${content}")
    string(REPLACE "\n" ";" lines "${content}")

    set(line_number 0)
    foreach(line IN LISTS lines)
        math(EXPR line_number "${line_number} + 1")
        if(line MATCHES "${occt_include_regex}")
            file(RELATIVE_PATH relative "${FEMAPP_SOURCE_DIR}" "${header}")
            string(APPEND violations "  ${relative}:${line_number}: ${line}\n")
        endif()
    endforeach()
endforeach()

if(checked EQUAL 0)
    message(FATAL_ERROR "No headers found under ${include_dir}")
endif()

if(violations)
    message(FATAL_ERROR
        "OpenCASCADE headers are not allowed in the public headers of geom:\n${violations}")
endif()

message(STATUS "No OpenCASCADE includes in ${checked} public headers of geom")
