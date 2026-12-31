find_package(Catch2 3 CONFIG REQUIRED)
find_package(TBB CONFIG REQUIRED)
include(Catch)

# femapp_add_test(<module> [SOURCES <files...>]) builds the test executable
# test_<module> against fem::<module> and registers its test cases with CTest.
# Without SOURCES it builds tests/unit/<module>/test_<module>.cpp; file names
# in SOURCES are relative to tests/unit/<module>/.
function(femapp_add_test module)
    cmake_parse_arguments(ARG "" "" "SOURCES" ${ARGN})
    if(NOT ARG_SOURCES)
        set(ARG_SOURCES "test_${module}.cpp")
    endif()
    list(TRANSFORM ARG_SOURCES PREPEND "unit/${module}/")

    set(target test_${module})
    add_executable(${target} ${ARG_SOURCES})
    target_link_libraries(${target} PRIVATE fem::${module} Catch2::Catch2WithMain)
    femapp_set_warnings(${target})
    # PRE_TEST: discover at ctest time, when the shared libraries are in place.
    catch_discover_tests(${target} DISCOVERY_MODE PRE_TEST)
endfunction()

femapp_add_test(platform)

femapp_add_test(core SOURCES
    test_assembler.cpp
    test_bar_extremes.cpp
    test_bar_geometry.cpp
    test_beam_connections.cpp
    test_beam_curved.cpp
    test_beam_element.cpp
    test_beam_loads.cpp
    test_beam_second_order.cpp
    test_beam_state.cpp
    test_buckling.cpp
    test_beam_validation.cpp
    test_beam_exact.cpp
    test_beam_warping.cpp
    test_flexural_torsional.cpp
    test_beam_verification.cpp
    test_core.cpp
    test_dof_map.cpp
    test_element_type.cpp
    test_expected.cpp
    test_direct_factor.cpp
    test_id_ranges.cpp
    test_isoparametric.cpp
    test_linear_solver.cpp
    test_mass_assembly.cpp
    test_mass_beam.cpp
    test_mass_beam_curved.cpp
    test_mass_continuum.cpp
    test_mass_frequencies.cpp
    test_lanczos.cpp
    test_modal_analysis.cpp
    test_modal_benchmarks.cpp
    test_nodal_mass.cpp
    test_time_function.cpp
    test_transient_analysis.cpp
    test_transient_benchmarks.cpp
    test_instability.cpp
    test_mesh.cpp
    test_mesh_measure.cpp
    test_mesh_surface.cpp
    test_model.cpp
    test_plane_analysis.cpp
    test_plane_element.cpp
    test_plane_fields.cpp
    test_shell_analysis.cpp
    test_shell_solutions.cpp
    test_mixed_models.cpp
    test_solid_ties.cpp
    test_plane_patch.cpp
    test_plane_tensor.cpp
    test_elasticity_2d_benchmarks.cpp
    test_elasticity_3d_benchmarks.cpp
    test_element_integration.cpp
    test_face_index.cpp
    test_iterative_solver.cpp
    test_solver_choice.cpp
    test_solid_analysis.cpp
    test_solid_element.cpp
    test_solid_fields.cpp
    test_solid_patch.cpp
    test_solid_tensor.cpp
    test_poisson.cpp
    test_pyramid14.cpp
    test_quadratic_analysis.cpp
    test_quadratic_benchmarks.cpp
    test_quadratic_continuum.cpp
    test_quadrature.cpp
    test_result_sampling.cpp
    test_run_control.cpp
    test_second_order_analysis.cpp
    test_shell_benchmarks.cpp
    test_shell_element.cpp
    test_shell_patch.cpp
    test_section.cpp
    test_section_mesh.cpp
    test_section_solid.cpp
    test_section_thin_walled.cpp
    test_shape_functions.cpp
    test_shape_functions_pyramid13.cpp
    test_static_validation.cpp
    test_truss_element.cpp
    test_truss_verification.cpp
    test_validation_quadratic.cpp)
# Feature 008d: the stages of the analysis (detail/static_stages.hpp) are tested
# directly, as test_io and test_render test their sources.
target_include_directories(test_core PRIVATE "${PROJECT_SOURCE_DIR}/src/core")
target_link_libraries(test_core PRIVATE TBB::tbb)
target_compile_definitions(test_core PRIVATE FEMAPP_EXPECTED_VERSION="${PROJECT_VERSION}")
# The test files of the beams instantiate many Eigen and Catch2 templates.
if(MSVC)
    target_compile_options(test_core PRIVATE /bigobj)
endif()

# REQ-006-05: replaces the global operator new to count allocations, so it is
# an executable of its own.
add_executable(test_allocations unit/core/test_allocations.cpp)
target_link_libraries(test_allocations PRIVATE fem::core Catch2::Catch2WithMain)
femapp_set_warnings(test_allocations)
catch_discover_tests(test_allocations DISCOVERY_MODE PRE_TEST)

femapp_add_test(geom SOURCES
    test_geom.cpp
    test_cad_exchange.cpp
    test_arc_curve.cpp
    test_command_input.cpp
    test_commands.cpp
    test_construction.cpp
    test_curve.cpp
    test_curve_algorithms.cpp
    test_dim_style.cpp
    test_dimension.cpp
    test_dimension_commands.cpp
    test_dimension_edit.cpp
    test_draw_commands.cpp
    test_drawing.cpp
    test_dynamic_input.cpp
    test_ellipse_curve.cpp
    test_entity_piece.cpp
    test_fillet_chamfer.cpp
    test_grips.cpp
    test_modify_commands.cpp
    test_layers.cpp
    test_measure.cpp
    test_measure_commands.cpp
    test_nurbs_curve.cpp
    test_offset.cpp
    test_plane_frame.cpp
    test_point_resolver.cpp
    test_region.cpp
    test_region_boolean.cpp
    test_mesh_region_command.cpp
    test_region_commands.cpp
    test_region_corners.cpp
    test_solid.cpp
    test_solid_boolean.cpp
    test_solid_edit.cpp
    test_solid_commands.cpp
    test_solid_record.cpp
    test_polyline_bulge.cpp
    test_array_join.cpp
    test_associate.cpp
    test_box_tree.cpp
    test_cad_step.cpp
    test_segment_contact.cpp
    test_stroke_font.cpp
    test_transform.cpp
    test_trim_extend.cpp
    test_sweep.cpp
    test_solid_faces_follow.cpp
    test_mesh_solid_command.cpp
    test_mesh_sweep_command.cpp
    test_surface.cpp
    test_face_geometry.cpp
    test_surface_create.cpp
    test_surface_commands.cpp
    test_surface_contacts.cpp
    test_ucs.cpp
    test_ucs_commands.cpp
    test_mesh_order_command.cpp
    test_sweep_chart.cpp)
# 015: the private headers of geom (detail/) are tested directly.
target_include_directories(test_geom PRIVATE "${PROJECT_SOURCE_DIR}/src/geom")
# 020 (T03): the STEP and IGES tests make their documents with
# OpenCASCADE directly, as geom does (shared libraries, ADR 0019).
find_package(OpenCASCADE CONFIG REQUIRED)
find_package(TBB CONFIG REQUIRED)
target_include_directories(test_geom SYSTEM PRIVATE "${OpenCASCADE_INCLUDE_DIR}")
target_link_libraries(test_geom PRIVATE TBB::tbb
    TKernel TKMath TKG3d TKGeomBase TKBRep TKTopAlgo TKPrim TKShHealing
    TKDE TKXSBase TKDESTEP TKDEIGES TKXCAF TKLCAF TKCAF TKCDF)
# 020 (T04, design §8): the STEP and IGES files the import tests read, made
# by OpenCASCADE directly at build time (not by the writer of geom).
add_executable(make_cad_fixtures tools/make_cad_fixtures.cpp)
target_compile_features(make_cad_fixtures PRIVATE cxx_std_20)
target_include_directories(make_cad_fixtures SYSTEM PRIVATE "${OpenCASCADE_INCLUDE_DIR}")
target_link_libraries(make_cad_fixtures PRIVATE
    TKernel TKMath TKG3d TKGeomBase TKBRep TKTopAlgo TKPrim TKBO TKShHealing
    TKDE TKXSBase TKDESTEP TKDEIGES TKXCAF TKLCAF TKCAF TKCDF)
set(FEMAPP_CAD_FIXTURES_DIR "${CMAKE_CURRENT_BINARY_DIR}/cad_fixtures")
set(_femapp_cad_fixtures part_mm.step part_in.step part_mm.igs part_in.igs assembly.step
    styled.step styled.igs loose_faces.step open_surface.step wires.step wires.igs
    truncated.step vertex.step)
list(TRANSFORM _femapp_cad_fixtures PREPEND "${FEMAPP_CAD_FIXTURES_DIR}/")
add_custom_command(OUTPUT ${_femapp_cad_fixtures}
    COMMAND make_cad_fixtures "${FEMAPP_CAD_FIXTURES_DIR}"
    DEPENDS make_cad_fixtures
    COMMENT "Making the STEP and IGES test files"
    VERBATIM)
add_custom_target(cad_fixtures DEPENDS ${_femapp_cad_fixtures})
add_dependencies(test_geom cad_fixtures)
target_compile_definitions(test_geom PRIVATE
    FEMAPP_CAD_FIXTURES_DIR="${FEMAPP_CAD_FIXTURES_DIR}"
    FEMAPP_TEST_DATA_DIR="${PROJECT_SOURCE_DIR}/tests/data")
femapp_add_test(mesher SOURCES
    test_cdt.cpp
    test_drawing_mesher.cpp
    test_free_mesher.cpp
    test_line_mesher.cpp
    test_mesh_quality.cpp
    test_predicates.cpp
    test_size_field.cpp
    test_surface_face.cpp
    test_surface_edges.cpp
    test_surface_mesher.cpp
    test_drawing_mesher_surface.cpp
    test_sweep_volume.cpp
    test_sweep_plan.cpp
    test_sweep_mesher.cpp
    test_sweep_check.cpp
    test_drawing_mesher_sweep.cpp
    test_transfinite.cpp
    test_order_elevator.cpp
    test_geometry_lookup.cpp
    test_curved_placement.cpp
    test_curving_fix.cpp
    test_drawing_curving.cpp
    test_tetra_mesher.cpp
    test_drawing_mesher_tetra.cpp
    test_curved_convergence.cpp)
# 021: the anchors of the bars (src/mesher/detail/line_anchors.hpp).
target_include_directories(test_mesher PRIVATE "${PROJECT_SOURCE_DIR}/src/mesher")
# Feature 010: the model document.
femapp_add_test(setup SOURCES
    test_build_plane.cpp
    test_build_shell.cpp
    test_build_mixed.cpp
    test_build_quadratic.cpp
    test_build_solid.cpp
    test_build_surface.cpp
    test_actions.cpp
    test_analysis.cpp
    test_build.cpp
    test_convert.cpp
    test_build_tetra.cpp
    test_curved_benchmarks.cpp
    test_curved_frame.cpp
    test_document.cpp
    test_editing.cpp
    test_follow_entities.cpp
    test_library.cpp
    test_solid_faces.cpp
    test_sweep_benchmarks.cpp
    test_units.cpp)
# 016: the curved frame against the arc reference of 008b (tests/unit/core).
target_include_directories(test_setup PRIVATE "${PROJECT_SOURCE_DIR}/src/setup"
                                              "${PROJECT_SOURCE_DIR}/tests/unit/core")
# 029: the chord meshes of test_curved_benchmarks (src/mesher/detail/order_elevator.hpp).
target_include_directories(test_setup PRIVATE "${PROJECT_SOURCE_DIR}/src/mesher")
# 028: the quadratic meshes of .msh files read by io (test_build_quadratic).
target_link_libraries(test_setup PRIVATE fem::io)
femapp_add_test(io SOURCES
    test_project_plane.cpp
    test_project_solid.cpp
    test_binary_format.cpp
    test_crc32.cpp
    test_gmsh_cursor.cpp
    test_gmsh_reader.cpp
    test_json_codec.cpp
    test_json_dependency.cpp
    test_project_file.cpp
    test_project_mesh.cpp
    test_project_model.cpp
    test_project_results.cpp
    test_project_v3.cpp
    test_project_v4.cpp
    test_project_v5.cpp
    test_project_v10.cpp
    test_project_v11.cpp
    test_project_v12.cpp
    test_project_v13.cpp
    test_project_v14.cpp
    test_project_v15.cpp
    test_project_v16.cpp
    test_project_v17.cpp
    test_project_v18.cpp
    test_project_v19.cpp
    test_surface_of_samples.cpp
    test_text_format.cpp
    test_vtu_export.cpp)
target_include_directories(test_io PRIVATE "${PROJECT_SOURCE_DIR}/src/io"
                                           "${PROJECT_SOURCE_DIR}/tests/unit/setup")
# REQ-003-26: sample .msh files live in tests/data.
target_compile_definitions(test_io PRIVATE FEMAPP_TEST_DATA_DIR="${PROJECT_SOURCE_DIR}/tests/data")
femapp_add_test(render SOURCES
    test_adaptive_levels.cpp
    test_plane_scene.cpp
    test_region_edge_pick.cpp
    test_cut_scene.cpp
    test_solid_face_pick.cpp
    test_solid_scene.cpp
    test_axis_gizmo_mesh.cpp
    test_backend.cpp
    test_camera.cpp
    test_colormap.cpp
    test_diagram_scene.cpp
    test_drawing_detail.cpp
    test_drawing_picker.cpp
    test_gpu_solver.cpp
    test_grid_spacing.cpp
    test_mesh_picker.cpp
    test_mesh_scene.cpp
    test_quadratic_faces.cpp
    test_quality_display.cpp
    test_result_overlay.cpp
    test_result_scene.cpp
    test_scene_renderer.cpp
    test_section_scene.cpp
    test_symbols.cpp)
# The renderer tests reach into the module's private headers and create a QRhi
# with the Null backend, which needs no GPU and no window.
target_include_directories(test_render PRIVATE "${PROJECT_SOURCE_DIR}/src/render")
target_link_libraries(test_render PRIVATE Qt6::GuiPrivate)

# REQ-001-09: the Qt-free modules must not include Qt headers.
add_test(NAME check_no_qt_includes
    COMMAND "${CMAKE_COMMAND}" "-DFEMAPP_SOURCE_DIR=${PROJECT_SOURCE_DIR}"
            -P "${PROJECT_SOURCE_DIR}/cmake/CheckNoQtIncludes.cmake")

# REQ-015-16: the public headers of geom must not include OpenCASCADE.
add_test(NAME check_no_occt_in_public_headers
    COMMAND "${CMAKE_COMMAND}" "-DFEMAPP_SOURCE_DIR=${PROJECT_SOURCE_DIR}"
            -P "${PROJECT_SOURCE_DIR}/cmake/CheckNoOcctInPublicHeaders.cmake")

# REQ-001-14, REQ-001-16: --version prints the project version without a window.
string(REPLACE "." "\\." _femapp_version_regex "${PROJECT_VERSION}")
add_test(NAME femapp_version COMMAND femapp --version)
set_tests_properties(femapp_version PROPERTIES
    PASS_REGULAR_EXPRESSION "femapp ${_femapp_version_regex}")

# REQ-001-11, REQ-001-15: the main window opens and the app exits on its own.
# REQ-002-29: the viewport renders at least one frame, here with the Null backend.
# It runs on the native window system: QRhiWidget does not initialize on Qt's
# "offscreen" platform. On a machine without a display, run ctest under xvfb-run.
add_test(NAME femapp_smoke COMMAND femapp --smoke-test)
set_tests_properties(femapp_smoke PROPERTIES
    TIMEOUT 30
    ENVIRONMENT "FEM_RHI_BACKEND=null"
    PASS_REGULAR_EXPRESSION "smoke test: frame rendered")

# REQ-002-06: with no graphics backend the window still opens and reports it.
add_test(NAME femapp_smoke_no_gpu COMMAND femapp --smoke-test)
set_tests_properties(femapp_smoke_no_gpu PROPERTIES
    TIMEOUT 30
    ENVIRONMENT "QT_QPA_PLATFORM=offscreen;FEM_RHI_BACKEND=fail"
    PASS_REGULAR_EXPRESSION "smoke test: viewport unavailable")

# REQ-002-10: QRhi must stay inside the render module.
add_test(NAME check_rhi_confined
    COMMAND "${CMAKE_COMMAND}" "-DFEMAPP_SOURCE_DIR=${PROJECT_SOURCE_DIR}"
            -P "${PROJECT_SOURCE_DIR}/cmake/CheckRhiConfined.cmake")

# NFR-003-01, NFR-003-02: reading benchmark, run by hand on a Release build
# (not registered with CTest). See tests/data/gmsh/README.md.
add_executable(bench_gmsh_read perf/bench_gmsh_read.cpp)
target_link_libraries(bench_gmsh_read PRIVATE fem::io)
femapp_set_warnings(bench_gmsh_read)

# NFR-004-02, NFR-004-03: import and selection benchmark, run by hand on a
# Release build (not registered with CTest).
add_executable(bench_mesh_scene perf/bench_mesh_scene.cpp)
target_link_libraries(bench_mesh_scene PRIVATE fem::io fem::render)
femapp_set_warnings(bench_mesh_scene)

# NFR-038-08, 10: saving and drawing a million elements, run by hand on a
# Release build (not registered with CTest).
add_executable(bench_large_scene perf/bench_large_scene.cpp)
target_include_directories(bench_large_scene PRIVATE "${PROJECT_SOURCE_DIR}/src/render")
target_link_libraries(bench_large_scene PRIVATE fem::io fem::render fem::setup Qt6::GuiPrivate)
femapp_set_warnings(bench_large_scene)

# REQ-028-23: the scenes of a quadratic result, run by hand on a Release
# build (not registered with CTest).
add_executable(bench_quadratic_scene perf/bench_quadratic_scene.cpp)
target_link_libraries(bench_quadratic_scene PRIVATE fem::render)
femapp_set_warnings(bench_quadratic_scene)

# NFR-014-01, 02: saving and opening a project through the job of the
# window, against the interface, run by hand on a Release build.
add_executable(bench_project_file perf/bench_project_file.cpp
    "${PROJECT_SOURCE_DIR}/src/app/analysis_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/check_issues.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/engine_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/plane_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/solid_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/shell_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_controller.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_controller.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/project_job.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/project_job.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/project_messages.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_display_settings.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/section_geometry.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/section_outlines.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/symbol_builder.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/transient_ranges.cpp")
set_target_properties(bench_project_file PROPERTIES AUTOMOC ON)
target_include_directories(bench_project_file PRIVATE "${PROJECT_SOURCE_DIR}/src/app")
target_link_libraries(bench_project_file PRIVATE fem::io fem::mesher fem::render fem::setup Qt6::Gui)
if(WIN32)
    target_link_libraries(bench_project_file PRIVATE psapi)
endif()
femapp_set_warnings(bench_project_file)

# NFR-005-01: object snap benchmark, run by hand on a Release build.
add_executable(bench_drafting perf/bench_drafting.cpp)
target_link_libraries(bench_drafting PRIVATE fem::geom)
femapp_set_warnings(bench_drafting)

# Feature 018 (T29, NFR-018-02, 03): the dimensions in a large drawing;
# run by hand on a Release build.
add_executable(bench_dimensions perf/bench_dimensions.cpp)
target_link_libraries(bench_dimensions PRIVATE fem::geom)
femapp_set_warnings(bench_dimensions)

# Feature 019 (T35, NFR-019-03, 04): REGION, the booleans and the geometry of
# many regions; run by hand on a Release build.
add_executable(bench_regions perf/bench_regions.cpp)
target_link_libraries(bench_regions PRIVATE fem::geom)
femapp_set_warnings(bench_regions)

# Feature 019b (T32, NFR-019b-03, 04): the solid booleans and fillets, a
# project of many solids and their screen geometry; run by hand on a
# Release build.
add_executable(bench_solids perf/bench_solids.cpp)
target_include_directories(bench_solids PRIVATE "${PROJECT_SOURCE_DIR}/src/render")
target_link_libraries(bench_solids PRIVATE fem::geom fem::io fem::render)
if(WIN32)
    target_link_libraries(bench_solids PRIVATE psapi)
endif()
femapp_set_warnings(bench_solids)

# Feature 020 (T28, NFR-020-01): reading and writing STEP; run by hand
# on a Release build.
add_executable(bench_cad_io perf/bench_cad_io.cpp)
target_link_libraries(bench_cad_io PRIVATE fem::geom)
femapp_set_warnings(bench_cad_io)

# Feature 021 (T07, NFR-021-01): the structured mesh of the regions; run by
# hand on a Release build.
add_executable(bench_transfinite perf/bench_transfinite.cpp)
target_link_libraries(bench_transfinite PRIVATE fem::geom fem::mesher)
femapp_set_warnings(bench_transfinite)

# Feature 022 (T09, NFR-022-01): the free mesh of the regions; run by hand
# on a Release build.
add_executable(bench_delaunay perf/bench_delaunay.cpp)
target_link_libraries(bench_delaunay PRIVATE fem::geom fem::mesher)
femapp_set_warnings(bench_delaunay)

# NFR-023-01, 02, 03: the quality of 1 million elements, run by hand on a
# Release build.
add_executable(bench_quality perf/bench_quality.cpp)
target_link_libraries(bench_quality PRIVATE fem::core fem::mesher fem::render)
femapp_set_warnings(bench_quality)

# Feature 015 (T16): the curve algorithms on the test circles, for reference;
# run by hand on a Release build.
add_executable(bench_curves perf/bench_curves.cpp)
target_include_directories(bench_curves PRIVATE unit/geom)
target_link_libraries(bench_curves PRIVATE fem::geom)
femapp_set_warnings(bench_curves)

# NFR-006-01 to 03: kernel benchmark, run by hand on a Release build.
add_executable(bench_kernel perf/bench_kernel.cpp)
target_include_directories(bench_kernel PRIVATE unit/core)
target_link_libraries(bench_kernel PRIVATE fem::core fem::io)
femapp_set_warnings(bench_kernel)

# NFR-024-01: 2D elasticity benchmark (100k Quad4), run by hand on a Release build.
add_executable(bench_elasticity_2d perf/bench_elasticity_2d.cpp)
target_link_libraries(bench_elasticity_2d PRIVATE fem::core)
femapp_set_warnings(bench_elasticity_2d)

add_executable(bench_elasticity_3d perf/bench_elasticity_3d.cpp)
target_link_libraries(bench_elasticity_3d PRIVATE fem::core fem::render)
femapp_set_warnings(bench_elasticity_3d)

# NFR-032-03: the assembly of the mass, run by hand on a Release build.
add_executable(bench_mass perf/bench_mass.cpp)
target_link_libraries(bench_mass PRIVATE fem::core)
femapp_set_warnings(bench_mass)

# NFR-033-03: the modal analysis, run by hand on a Release build.
add_executable(bench_modal perf/bench_modal.cpp)
target_link_libraries(bench_modal PRIVATE fem::core fem::render)
femapp_set_warnings(bench_modal)

# NFR-035-05: the shells, run by hand on a Release build.
add_executable(bench_shell perf/bench_shell.cpp)
target_link_libraries(bench_shell PRIVATE fem::core)
femapp_set_warnings(bench_shell)

# NFR-036-05: bars, shells and 3D elements joined, run by hand on a Release build.
add_executable(bench_mixed perf/bench_mixed.cpp)
target_link_libraries(bench_mixed PRIVATE fem::core)
femapp_set_warnings(bench_mixed)

# NFR-034-03: the transient analysis, run by hand on a Release build.
add_executable(bench_transient perf/bench_transient.cpp)
target_link_libraries(bench_transient PRIVATE fem::core fem::render)
femapp_set_warnings(bench_transient)

# NFR-026-01: the swept meshes, run by hand on a Release build.
add_executable(bench_sweep perf/bench_sweep.cpp)
target_link_libraries(bench_sweep PRIVATE fem::mesher)
target_include_directories(bench_sweep PRIVATE "${PROJECT_SOURCE_DIR}/src/mesher")
femapp_set_warnings(bench_sweep)

# NFR-027-01: the surface meshes, run by hand on a Release build.
add_executable(bench_surface perf/bench_surface.cpp)
target_link_libraries(bench_surface PRIVATE fem::mesher)
target_include_directories(bench_surface PRIVATE "${PROJECT_SOURCE_DIR}/src/mesher")
femapp_set_warnings(bench_surface)

# NFR-037-04: the tetrahedral meshes, run by hand on a Release build.
add_executable(bench_tetra perf/bench_tetra.cpp)
target_link_libraries(bench_tetra PRIVATE fem::mesher)
femapp_set_warnings(bench_tetra)

# NFR-007-02: truss analysis benchmark, run by hand on a Release build.
add_executable(bench_truss perf/bench_truss.cpp)
target_link_libraries(bench_truss PRIVATE fem::core)
femapp_set_warnings(bench_truss)

# NFR-010-01: model document benchmark, run by hand on a Release build.
add_executable(bench_setup perf/bench_setup.cpp)
target_link_libraries(bench_setup PRIVATE fem::setup)
femapp_set_warnings(bench_setup)

# NFR-009-01: line mesher benchmark, run by hand on a Release build.
add_executable(bench_line_mesh perf/bench_line_mesh.cpp)
target_link_libraries(bench_line_mesh PRIVATE fem::mesher)
femapp_set_warnings(bench_line_mesh)

# NFR-008-02: frame analysis benchmark, run by hand on a Release build.
add_executable(bench_frame perf/bench_frame.cpp)
target_link_libraries(bench_frame PRIVATE fem::core)
femapp_set_warnings(bench_frame)

# NFR-011-01, 02: the interface while the analysis job runs, run by hand on
# a Release build.
add_executable(bench_analysis_job perf/bench_analysis_job.cpp
    "${PROJECT_SOURCE_DIR}/src/app/analysis_job.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/analysis_job.hpp")
set_target_properties(bench_analysis_job PROPERTIES AUTOMOC ON)
target_include_directories(bench_analysis_job PRIVATE "${PROJECT_SOURCE_DIR}/src/app")
target_link_libraries(bench_analysis_job PRIVATE fem::mesher fem::setup Qt6::Core)
femapp_set_warnings(bench_analysis_job)

# NFR-012-02: the preparation of a result for the viewport against the
# interface, run by hand on a Release build.
add_executable(bench_result_view perf/bench_result_view.cpp
    "${PROJECT_SOURCE_DIR}/src/app/analysis_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/check_issues.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/engine_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/plane_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/solid_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/shell_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_controller.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_controller.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_display_settings.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_view.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_view.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/section_geometry.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/section_outlines.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/symbol_builder.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/transient_ranges.cpp")
set_target_properties(bench_result_view PROPERTIES AUTOMOC ON)
target_include_directories(bench_result_view PRIVATE "${PROJECT_SOURCE_DIR}/src/app")
target_link_libraries(bench_result_view PRIVATE fem::io fem::mesher fem::render fem::setup Qt6::Gui)
femapp_set_warnings(bench_result_view)

# REQ-034-15: the display of the instants of a transient result, run by hand
# on a Release build.
add_executable(bench_instants perf/bench_instants.cpp
    "${PROJECT_SOURCE_DIR}/src/app/analysis_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/check_issues.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/engine_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/plane_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/solid_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/shell_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_controller.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_controller.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_display_settings.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_view.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_view.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/section_geometry.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/section_outlines.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/symbol_builder.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/transient_ranges.cpp")
set_target_properties(bench_instants PROPERTIES AUTOMOC ON)
target_include_directories(bench_instants PRIVATE "${PROJECT_SOURCE_DIR}/src/app")
target_link_libraries(bench_instants PRIVATE fem::io fem::mesher fem::render fem::setup Qt6::Gui)
femapp_set_warnings(bench_instants)

# NFR-013-01, 02: the force diagrams and the extruded sections against the
# interface, run by hand on a Release build.
add_executable(bench_diagrams perf/bench_diagrams.cpp
    "${PROJECT_SOURCE_DIR}/src/app/analysis_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/check_issues.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/engine_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/plane_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/solid_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/shell_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_controller.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_controller.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_section_view.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_section_view.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_display_settings.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_view.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_view.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/section_geometry.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/section_outlines.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/symbol_builder.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/transient_ranges.cpp")
set_target_properties(bench_diagrams PROPERTIES AUTOMOC ON)
target_include_directories(bench_diagrams PRIVATE "${PROJECT_SOURCE_DIR}/src/app")
target_link_libraries(bench_diagrams PRIVATE fem::io fem::mesher fem::render fem::setup Qt6::Gui)
femapp_set_warnings(bench_diagrams)

# NFR-011-03: cost of the run control, run by hand on a Release build.
add_executable(bench_run_control perf/bench_run_control.cpp)
target_link_libraries(bench_run_control PRIVATE fem::core)
femapp_set_warnings(bench_run_control)

# REQ-004-03: command line parsing of the application, built on its own.
# Feature 009: also the mesh job of the MESH command, with a QCoreApplication.
add_executable(test_app
    unit/app/test_plane_text.cpp
    unit/app/test_plane_results.cpp
    unit/app/test_solid_results.cpp
    unit/app/test_shell_results.cpp
    unit/app/test_analysis_job.cpp
    unit/app/test_analysis_text.cpp
    unit/app/test_background_threads.cpp
    unit/app/test_check_issues.cpp
    unit/app/test_cli_options.cpp
    unit/app/test_fields.cpp
    unit/app/test_layer_model.cpp
    unit/app/test_mesh_runner.cpp
    unit/app/test_line_mesh_text.cpp
    unit/app/test_quality_text.cpp
    unit/app/test_model_controller.cpp
    unit/app/test_model_section_view.cpp
    unit/app/test_model_tree.cpp
    unit/app/test_project_job.cpp
    unit/app/test_project_restore.cpp
    unit/app/test_project_session.cpp
    unit/app/test_recent_files.cpp
    unit/app/test_recovery.cpp
    unit/app/test_result_display.cpp
    unit/app/test_result_view.cpp
    unit/app/test_results_model.cpp
    unit/app/test_section_geometry.cpp
    unit/app/test_section_outlines.cpp
    unit/app/test_symbol_builder.cpp
    "${PROJECT_SOURCE_DIR}/src/app/analysis_job.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/analysis_job.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/analysis_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/analysis_text.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/check_issues.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/cli_options.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/engine_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/fields.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/layer_model.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/layer_model.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/mesh_runner.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/mesh_runner.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/line_mesh_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_controller.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_controller.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_section_view.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_section_view.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_tree.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/model_tree.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/project_job.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/project_job.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/project_messages.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/project_session.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/project_session.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/plane_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/solid_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/shell_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/plane_text.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/quality_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/quality_text.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/recent_files.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/recovery.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/recovery.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_display_settings.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_view.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/result_view.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/results_model.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/results_model.hpp"
    "${PROJECT_SOURCE_DIR}/src/app/section_geometry.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/section_outlines.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/symbol_builder.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/time_function_text.cpp"
    "${PROJECT_SOURCE_DIR}/src/app/transient_ranges.cpp")
set_target_properties(test_app PROPERTIES AUTOMOC ON)
target_include_directories(test_app PRIVATE "${PROJECT_SOURCE_DIR}/src/app"
                                            "${PROJECT_SOURCE_DIR}/tests/unit/setup")
target_compile_features(test_app PRIVATE cxx_std_20)
target_compile_definitions(test_app PRIVATE FEMAPP_TEST_DATA_DIR="${PROJECT_SOURCE_DIR}/tests/data")
target_link_libraries(test_app PRIVATE fem::io fem::mesher fem::render fem::setup Qt6::Gui Catch2::Catch2WithMain)
femapp_set_warnings(test_app)
catch_discover_tests(test_app DISCOVERY_MODE PRE_TEST)

# Features 012 and 014: the widgets of the app, on the offscreen platform,
# up to the main window (T20): built with every source of the app.
get_property(FEMAPP_APP_SOURCES GLOBAL PROPERTY FEMAPP_APP_SOURCES)
add_executable(test_app_widgets
    unit/app_widgets/test_language.cpp
    unit/app_widgets/test_plane_ui.cpp
    unit/app_widgets/test_quadratic_ui.cpp
    unit/app_widgets/test_modal_ui.cpp
    unit/app_widgets/test_transient_ui.cpp
    unit/app_widgets/test_time_history.cpp
    unit/app_widgets/test_nodal_mass_ui.cpp
    unit/app_widgets/test_solid_ui.cpp
    unit/app_widgets/test_shell_ui.cpp
    unit/app_widgets/test_mixed_ui.cpp
    unit/app_widgets/test_sweep_ui.cpp
    unit/app_widgets/test_solid_i18n.cpp
    unit/app_widgets/test_cad_import.cpp
    unit/app_widgets/test_drafting_commands.cpp
    unit/app_widgets/test_drafting_edit.cpp
    unit/app_widgets/test_dimensions.cpp
    unit/app_widgets/test_main_window_project.cpp
    unit/app_widgets/test_mesh_quality_ui.cpp
    unit/app_widgets/test_region_mesh.cpp
    unit/app_widgets/test_regions.cpp
    unit/app_widgets/test_result_display_bar.cpp
    unit/app_widgets/test_solids.cpp
    unit/app_widgets/test_surface_ui.cpp
    unit/app_widgets/test_view_state.cpp
    ${FEMAPP_APP_SOURCES})
set_target_properties(test_app_widgets PROPERTIES AUTOMOC ON)
target_include_directories(test_app_widgets PRIVATE "${PROJECT_SOURCE_DIR}/src/app"
                                                    "${PROJECT_SOURCE_DIR}/src/render"
                                                    "${PROJECT_SOURCE_DIR}/tests/unit/setup")
target_compile_features(test_app_widgets PRIVATE cxx_std_20)
target_compile_definitions(test_app_widgets PRIVATE FEMAPP_TEST_DATA_DIR="${PROJECT_SOURCE_DIR}/tests/data"
                                                    FEMAPP_CAD_FIXTURES_DIR="${CMAKE_CURRENT_BINARY_DIR}/cad_fixtures"
                                                    FEMAPP_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
                                                    FEMAPP_PT_BR_QM="${PROJECT_BINARY_DIR}/src/app/femapp_pt_BR.qm")
# The translations are compiled with femapp (feature 041).
add_dependencies(test_app_widgets cad_fixtures femapp)
target_link_libraries(test_app_widgets PRIVATE fem::core fem::geom fem::mesher fem::io fem::render
                                               fem::setup Qt6::Widgets Catch2::Catch2WithMain)
femapp_set_warnings(test_app_widgets)
catch_discover_tests(test_app_widgets DISCOVERY_MODE PRE_TEST)

# REQ-004-31: the viewport shows a real mesh, here with the Null backend.
add_test(NAME femapp_smoke_mesh
    COMMAND femapp --smoke-test "${PROJECT_SOURCE_DIR}/tests/data/gmsh/box_tet4.msh")
set_tests_properties(femapp_smoke_mesh PROPERTIES
    TIMEOUT 30
    ENVIRONMENT "FEM_RHI_BACKEND=null"
    PASS_REGULAR_EXPRESSION "smoke test: mesh rendered")

# NFR-008b-02: solid polygon section benchmark, run by hand on a Release build.
add_executable(bench_section perf/bench_section.cpp)
target_link_libraries(bench_section PRIVATE fem::core)
femapp_set_warnings(bench_section)

# Feature 038: the parts of the direct solver, run by hand on a Release build.
add_executable(bench_direct perf/bench_direct.cpp)
target_include_directories(bench_direct PRIVATE "${PROJECT_SOURCE_DIR}/src/core")
target_link_libraries(bench_direct PRIVATE fem::core TBB::tbb)
femapp_set_warnings(bench_direct)
