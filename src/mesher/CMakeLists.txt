# ADR 0004: parallelism, private and linked dynamically.
find_package(TBB CONFIG REQUIRED)

femapp_add_module(mesher
    SOURCES
        line_mesher.cpp
        segment_bvh.cpp
    PUBLIC_DEPS
        fem::core
        fem::geom
    PRIVATE_DEPS
        TBB::tbb)

# Private headers (detail/), also visible to the module's own unit tests.
target_include_directories(fem_mesher PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
# 015: the contact of two pieces (geom detail/segment_contact.hpp), until the
# mesher reads the drawing through the curves of geom (015 T14).
target_include_directories(fem_mesher PRIVATE "${PROJECT_SOURCE_DIR}/src/geom")
