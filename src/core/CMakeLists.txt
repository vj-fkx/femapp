find_package(Eigen3 CONFIG REQUIRED)
find_package(spdlog CONFIG REQUIRED)
find_package(tl-expected CONFIG REQUIRED)
# ADR 0004: parallelism of the core, private and linked dynamically.
find_package(TBB CONFIG REQUIRED)

configure_file(version_config.hpp.in "${CMAKE_CURRENT_BINARY_DIR}/generated/version_config.hpp" @ONLY)

femapp_add_module(core
    SOURCES
        assembler.cpp
        bar_geometry.cpp
        beam_element.cpp
        beam_exact.cpp
        beam_iso.cpp
        beam_loads.cpp
        beam_result.cpp
        beam_state.cpp
        detail/continuum_mass.cpp
        detail/block_matrix.cpp
        detail/dense_kernels.cpp
        detail/fallback_solver.cpp
        detail/lanczos.cpp
        detail/modal_step.cpp
        detail/multifrontal.cpp
        detail/ordering.cpp
        detail/quadratic_continuum.cpp
        detail/shell_points.cpp
        detail/solid_locator.cpp
        detail/solid_ties.cpp
        detail/vibration.cpp
        dof_map.cpp
        element_integration.cpp
        element_reference_coordinates.inc
        element_type.cpp
        id_ranges.cpp
        instability.cpp
        isoparametric.cpp
        linear_solver.cpp
        linear_static.cpp
        mass_matrix.cpp
        modal_analysis.cpp
        mesh.cpp
        mesh_builder.cpp
        mesh_measure.cpp
        mesh_surface.cpp
        model.cpp
        model_validation.cpp
        plane.cpp
        plane_element.cpp
        shell.cpp
        shell_element.cpp
        plane_fields.cpp
        iterative_solver.cpp
        solid.cpp
        solid_element.cpp
        solid_fields.cpp
        quadrature.cpp
        result_sampling.cpp
        section.cpp
        section_mesh.cpp
        section_solid.cpp
        section_thin_walled.cpp
        shape_functions.cpp
        buckling.cpp
        second_order.cpp
        static_analysis.cpp
        time_function.cpp
        transient_analysis.cpp
        truss_element.cpp
        version.cpp
    PUBLIC_DEPS
        Eigen3::Eigen
        spdlog::spdlog
        tl::expected
    PRIVATE_DEPS
        fem::platform
        TBB::tbb)

target_include_directories(fem_core PRIVATE
    "${CMAKE_CURRENT_BINARY_DIR}/generated"
    # Private headers, also visible to the module's own unit tests.
    "${CMAKE_CURRENT_SOURCE_DIR}")

# The buckling search instantiates the dense real QZ and eigen solvers of
# Eigen (feature 008d, the quadratic pencil).
if(MSVC)
    set_source_files_properties(buckling.cpp PROPERTIES COMPILE_OPTIONS /bigobj)
endif()

# REQ-038-03: one file with the AVX2 instructions, chosen at run time.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(AMD64|x86_64)$")
    target_sources(fem_core PRIVATE detail/dense_kernels_avx2.cpp)
    target_compile_definitions(fem_core PRIVATE FEM_CORE_AVX2)
    if(MSVC)
        set_source_files_properties(detail/dense_kernels_avx2.cpp PROPERTIES
            COMPILE_OPTIONS "/arch:AVX2")
    else()
        set_source_files_properties(detail/dense_kernels_avx2.cpp PROPERTIES
            COMPILE_OPTIONS "-mavx2;-mfma;-O2")
    endif()
endif()
