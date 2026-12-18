# Feature 014 (ADR 0012): the project file over the drawing, the model
# document and the mesh map, in JSON.
find_package(nlohmann_json CONFIG REQUIRED)

femapp_add_module(io
    SOURCES
        binary_format.cpp
        binary_format.hpp
        crc32.cpp
        crc32.hpp
        dxf_colors.cpp
        dxf_colors.hpp
        dxf_lexer.cpp
        dxf_lexer.hpp
        dxf_ocs.cpp
        dxf_ocs.hpp
        dxf_reader.cpp
        dxf_writer.cpp
        gmsh_cursor.cpp
        gmsh_cursor.hpp
        gmsh_reader.cpp
        json_codec.cpp
        json_codec.hpp
        project.cpp
        project_migration.cpp
        project_migration.hpp
        project_model.cpp
        project_model.hpp
        project_results.cpp
        project_results.hpp
        text_format.cpp
        text_format.hpp
        vtu_export.cpp
    PUBLIC_DEPS
        fem::core
        fem::geom
        fem::mesher
        fem::setup
        nlohmann_json::nlohmann_json)

# Private headers, also visible to the module's own unit tests.
target_include_directories(fem_io PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
