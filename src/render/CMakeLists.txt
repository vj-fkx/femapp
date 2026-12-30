find_package(Eigen3 CONFIG REQUIRED)
find_package(TBB CONFIG REQUIRED)

femapp_add_module(render
    SOURCES
        axis_gizmo_mesh.cpp
        axis_gizmo_mesh.hpp
        axis_labels.cpp
        axis_labels.hpp
        backend.cpp
        camera.cpp
        colormap.cpp
        compute_device.cpp
        compute_device.hpp
        diagram_layer.cpp
        diagram_layer.hpp
        diagram_scene.cpp
        drawing_detail.cpp
        drawing_detail.hpp
        drawing_gpu.cpp
        drawing_gpu.hpp
        drawing_picker.cpp
        gpu_solver.cpp
        grid_spacing.cpp
        mesh_gpu.cpp
        mesh_gpu.hpp
        mesh_picker.cpp
        pick_util.hpp
        mesh_scene.cpp
        plane_layer.cpp
        plane_layer.hpp
        plane_scene.cpp
        quality_display.cpp
        region_edge_pick.cpp
        solid_util.hpp
        cut_scene.cpp
        detail/adaptive_levels.cpp
        detail/adaptive_levels.hpp
        detail/quadratic_faces.cpp
        detail/quadratic_faces.hpp
        face_pick.cpp
        solid_face_pick.cpp
        solid_scene.cpp
        result_display.cpp
        result_layer.cpp
        result_layer.hpp
        result_overlay.cpp
        result_overlay.hpp
        result_picker.cpp
        result_scene.cpp
        rhi_util.cpp
        rhi_util.hpp
        section_layer.cpp
        section_layer.hpp
        section_scene.cpp
        selection.cpp
        selection_overlay.cpp
        selection_overlay.hpp
        symbol_layer.cpp
        symbol_layer.hpp
        scene_renderer.cpp
        scene_renderer.hpp
        viewport.cpp
        # Listed so that AUTOMOC processes the Q_OBJECT in the public header.
        include/fem/render/viewport.hpp
    PUBLIC_DEPS
        fem::core
        fem::geom
        Eigen3::Eigen
        Qt6::Gui
        Qt6::Widgets
    PRIVATE_DEPS
        # QRhi is semi-public API (ADR 0002). It must not leak out of this module.
        Qt6::GuiPrivate
        # Feature 025 (ADR 0024): the cut section in parallel.
        TBB::tbb)

set_target_properties(fem_render PROPERTIES AUTOMOC ON)

# Private headers, visible to the module's own unit tests only.
target_include_directories(fem_render PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")

# REQ-002-30: one GLSL source per shader, compiled for every backend at build
# time. GLSL 100 es / 120 are left out: the grid needs screen-space derivatives.
qt_add_shaders(fem_render "fem_render_shaders"
    PREFIX "/fem/render"
    GLSL "300es,330"
    FILES
        shaders/diagram.vert
        shaders/diagram.frag
        shaders/grid.vert
        shaders/grid.frag
        shaders/gizmo.vert
        shaders/gizmo.frag
        shaders/label.vert
        shaders/label.frag
        shaders/mesh_face.vert
        shaders/mesh_face.frag
        shaders/mesh_line.vert
        shaders/mesh_line.frag
        shaders/mesh_point.vert
        shaders/mesh_point.frag
        shaders/mesh_segment.vert
        shaders/plane.vert
        shaders/plane.frag
        shaders/plane_line.vert
        shaders/plane_line.frag
        shaders/region_fill.vert
        shaders/region_fill.frag
        shaders/result_line.vert
        shaders/result_line.frag
        shaders/result_point.vert
        shaders/result_point.frag
        shaders/solid_face.vert
        shaders/solid_face.frag
        shaders/section.vert
        shaders/section.frag
        shaders/symbol.vert
        shaders/symbol.frag)

# Feature 038: the solver on the GPU, with one or four systems at once. Compute
# shaders need newer versions of GLSL than the others.
foreach(lanes 1 4)
    set(solver_outputs "")
    foreach(name product update restrict coarse prolong turn)
        list(APPEND solver_outputs "shaders/solver_${name}_${lanes}.comp.qsb")
    endforeach()
    qt_add_shaders(fem_render "fem_render_solver_shaders_${lanes}"
        PREFIX "/fem/render"
        GLSL "310es,430"
        DEFINES "LANES=${lanes}"
        FILES
            shaders/solver_product.comp
            shaders/solver_update.comp
            shaders/solver_restrict.comp
            shaders/solver_coarse.comp
            shaders/solver_prolong.comp
            shaders/solver_turn.comp
        OUTPUTS ${solver_outputs})
    foreach(step 0 1)
        if(step EQUAL 0)
            set(name alpha)
        else()
            set(name beta)
        endif()
        qt_add_shaders(fem_render "fem_render_solver_${name}_${lanes}"
            PREFIX "/fem/render"
            GLSL "310es,430"
            DEFINES "LANES=${lanes};STEP=${step}"
            FILES shaders/solver_scalars.comp
            OUTPUTS "shaders/solver_${name}_${lanes}.comp.qsb")
    endforeach()
endforeach()

if(WIN32)
    # The card to calculate on, of a laptop with two.
    target_link_libraries(fem_render PRIVATE dxgi)
endif()
