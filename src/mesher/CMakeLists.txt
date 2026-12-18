femapp_add_module(mesher
    SOURCES
        drawing_mesher.cpp
        line_mesher.cpp
        transfinite_mesher.cpp
    PUBLIC_DEPS
        fem::core
        fem::geom)

# 015: the contact of two pieces (geom detail/segment_contact.hpp), until the
# mesher reads the drawing through the curves of geom (015 T14).
target_include_directories(fem_mesher PRIVATE "${PROJECT_SOURCE_DIR}/src/geom")
