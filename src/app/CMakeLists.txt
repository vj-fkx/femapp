# Every source of the app but main.cpp: the tests of the main window build
# them too (feature 014, T20).
set(FEMAPP_APP_SOURCES
    analysis_job.cpp
    analysis_job.hpp
    analysis_settings_dialog.cpp
    analysis_settings_dialog.hpp
    analysis_text.cpp
    analysis_text.hpp
    background_threads.hpp
    cad_job.cpp
    cad_job.hpp
    cad_report_dialog.cpp
    cad_report_dialog.hpp
    cad_text.cpp
    cad_text.hpp
    check_issues.cpp
    check_issues.hpp
    check_panel.cpp
    check_panel.hpp
    cli_options.cpp
    cli_options.hpp
    command_line_widget.cpp
    command_line_widget.hpp
    dim_style_model.cpp
    dim_style_model.hpp
    dim_style_panel.cpp
    dim_style_panel.hpp
    drafting_controller.cpp
    drafting_controller.hpp
    drafting_settings_dialog.cpp
    drafting_settings_dialog.hpp
    drawing_undo_command.hpp
    engine_text.cpp
    engine_text.hpp
    field_editor.cpp
    field_editor.hpp
    fields.cpp
    fields.hpp
    instant_bar.cpp
    instant_bar.hpp
    language.cpp
    language.hpp
    layer_model.cpp
    layer_model.hpp
    layer_panel.cpp
    layer_panel.hpp
    mesh_runner.cpp
    mesh_runner.hpp
    line_mesh_text.cpp
    line_mesh_text.hpp
    main_window.cpp
    main_window.hpp
    mesh_import.cpp
    mesh_import.hpp
    model_controller.cpp
    model_controller.hpp
    model_dialogs.cpp
    model_dialogs.hpp
    model_section_view.cpp
    model_section_view.hpp
    model_tree.cpp
    model_tree.hpp
    project_job.cpp
    project_job.hpp
    project_messages.cpp
    project_session.cpp
    project_session.hpp
    property_panel.cpp
    property_panel.hpp
    plane_text.cpp
    plane_text.hpp
    solid_text.cpp
    solid_text.hpp
    shell_text.cpp
    shell_text.hpp
    quality_controller.cpp
    quality_controller.hpp
    quality_histogram.cpp
    quality_histogram.hpp
    quality_panel.cpp
    quality_panel.hpp
    quality_text.cpp
    quality_text.hpp
    recent_files.cpp
    recent_files.hpp
    recovery.cpp
    recovery.hpp
    result_display_bar.cpp
    result_display_bar.hpp
    result_display_settings.cpp
    result_display_settings.hpp
    result_view.cpp
    result_view.hpp
    results_model.cpp
    results_model.hpp
    results_panel.cpp
    results_panel.hpp
    section_geometry.cpp
    section_geometry.hpp
    section_outlines.cpp
    section_outlines.hpp
    section_view.cpp
    section_view.hpp
    symbol_builder.cpp
    symbol_builder.hpp
    thin_walled_table.cpp
    thin_walled_table.hpp
    time_function_editor.cpp
    time_function_editor.hpp
    time_function_text.cpp
    time_function_text.hpp
    time_history.cpp
    time_history.hpp
    time_history_panel.cpp
    time_history_panel.hpp
    time_plot.cpp
    time_plot.hpp
    transient_ranges.cpp
    transient_ranges.hpp
    ucs_model.cpp
    ucs_model.hpp
    ucs_panel.cpp
    ucs_panel.hpp
    view_state.cpp
    view_state.hpp
)
list(TRANSFORM FEMAPP_APP_SOURCES PREPEND "${CMAKE_CURRENT_SOURCE_DIR}/")
set_property(GLOBAL PROPERTY FEMAPP_APP_SOURCES "${FEMAPP_APP_SOURCES}")

qt_add_executable(femapp WIN32 MACOSX_BUNDLE
    main.cpp
    ${FEMAPP_APP_SOURCES})

set_target_properties(femapp PROPERTIES AUTOMOC ON)
target_compile_features(femapp PRIVATE cxx_std_20)
target_link_libraries(femapp PRIVATE
    fem::core
    fem::geom
    fem::mesher
    fem::setup
    fem::io
    fem::render
    Qt6::Widgets)
femapp_set_warnings(femapp)

# REQ-001-17: translations are embedded as resources under :/i18n.
qt_add_translations(femapp
    TS_FILES i18n/femapp_pt_BR.ts
    RESOURCE_PREFIX "/i18n")

# REQ-001-30: on Windows, copy the Qt DLLs and plugins next to the executables
# so that femapp and the tests run straight from the build tree.
if(WIN32)
    get_target_property(_qmake_location Qt6::qmake IMPORTED_LOCATION)
    get_filename_component(_qt_bin_dir "${_qmake_location}" DIRECTORY)
    add_custom_command(TARGET femapp POST_BUILD
        COMMAND "${_qt_bin_dir}/windeployqt.exe"
                --translations pt_BR --no-compiler-runtime
                --no-system-d3d-compiler --no-opengl-sw
                # The smoke test runs with QT_QPA_PLATFORM=offscreen.
                --include-plugins qoffscreen
                "$<TARGET_FILE:femapp>"
        COMMENT "Deploying Qt runtime next to femapp"
        VERBATIM)
endif()
