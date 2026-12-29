# 027 (design ง5.8): the faces of the surfaces meshed in parallel.
find_package(TBB CONFIG REQUIRED)

femapp_add_module(mesher
    SOURCES
        detail/cdt.cpp
        detail/curved_placement.cpp
        detail/curving_fix.cpp
        detail/geometry_lookup.cpp
        detail/order_elevator.cpp
        detail/predicates.cpp
        detail/quality_kernels.cpp
        detail/quad_split.cpp
        detail/region_border.cpp
        detail/size_field.cpp
        detail/surface_edges.cpp
        detail/surface_face.cpp
        detail/sweep_check.cpp
        detail/sweep_plan.cpp
        detail/sweep_volume.cpp
        detail/tetra_complex.cpp
        detail/tetra_recovery.cpp
        detail/tetra_refine.cpp
        detail/tetra_solids.cpp
        drawing_mesher.cpp
        free_mesher.cpp
        line_mesher.cpp
        mesh_quality.cpp
        surface_mesher.cpp
        sweep_mesher.cpp
        tetra_mesher.cpp
        transfinite_mesher.cpp
    PUBLIC_DEPS
        fem::core
        fem::geom
    PRIVATE_DEPS
        TBB::tbb)

# 015: the contact of two pieces (geom detail/segment_contact.hpp), until the
# mesher reads the drawing through the curves of geom (015 T14).
target_include_directories(fem_mesher PRIVATE "${PROJECT_SOURCE_DIR}/src/geom")

# 022: the detail headers of the free mesh ("detail/cdt.hpp", ...).
target_include_directories(fem_mesher PRIVATE "${PROJECT_SOURCE_DIR}/src/mesher")

# 022 (design ยง5.1, NFR-022-02): the exact predicates need every operation
# rounded as written, with no fused multiply-add.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set_source_files_properties(detail/predicates.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")
elseif(MSVC)
    set_source_files_properties(detail/predicates.cpp PROPERTIES COMPILE_OPTIONS "/fp:precise")
endif()
