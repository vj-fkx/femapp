find_package(Eigen3 CONFIG REQUIRED)
# Feature 016: the refusals of the layer changes (design §4).
find_package(tl-expected CONFIG REQUIRED)
find_package(OpenCASCADE CONFIG REQUIRED)
# ADR 0004: parallelism, private and linked dynamically (the pairs of the
# BoxTree, 015).
find_package(TBB CONFIG REQUIRED)

# OpenCASCADE is a PRIVATE dependency: its headers must never leak out of this
# module, and it must be a shared library (LGPL).
# Feature 019 (ADR 0017): the booleans of the regions need TKGeomAlgo, TKBO,
# TKBool and TKShHealing. Feature 019b (ADR 0018): the fillets and chamfers
# of the solids need TKFillet, their triangulation TKMesh. Feature 020
# (ADR 0019): STEP and IGES through XCAF need the data exchange toolkits
# (TKDE, TKXSBase, TKDESTEP, TKDEIGES) and the XCAF document (TKXCAF and
# what it pulls: TKLCAF, TKCAF, TKCDF, TKVCAF, TKV3d, TKService).
set(FEMAPP_OCCT_LIBS
    TKernel TKMath TKG3d TKGeomBase TKBRep TKTopAlgo TKPrim
    TKGeomAlgo TKBO TKBool TKShHealing
    TKFillet TKMesh
    TKDE TKXSBase TKDESTEP TKDEIGES
    TKXCAF TKLCAF TKCAF TKCDF TKVCAF TKV3d TKService)

foreach(lib IN LISTS FEMAPP_OCCT_LIBS)
    get_target_property(_type ${lib} TYPE)
    if(NOT _type STREQUAL "SHARED_LIBRARY")
        message(FATAL_ERROR
            "OpenCASCADE library ${lib} is a ${_type}; it must be a shared library. "
            "Use one of the project vcpkg triplets (see cmake/triplets).")
    endif()
endforeach()

femapp_add_module(geom
    SOURCES
        arc_curve.cpp
        array_join.cpp
        detail/occt_region.cpp
        detail/occt_solid.cpp
        detail/occt_isolines.cpp
        detail/occt_exchange.cpp
        detail/occt_sweep.cpp
        detail/occt_face_geometry.cpp
        detail/occt_surface.cpp
        detail/occt_surface_contacts.cpp
        associate.cpp
        box_tree.cpp
        cad_exchange.cpp
        command_input.cpp
        commands.cpp
        construction.cpp
        curve.cpp
        curve_closest.cpp
        curve_division.cpp
        curve_intersection.cpp
        curve_length.cpp
        dim_style.cpp
        dimension.cpp
        dimension_commands.cpp
        draw_commands.cpp
        entity_piece.cpp
        drawing.cpp
        dynamic_input.cpp
        edit_commands.cpp
        ellipse_curve.cpp
        fillet_chamfer.cpp
        grip_command.cpp
        grips.cpp
        kernel_check.cpp
        layers.cpp
        measure.cpp
        measure_commands.cpp
        mesh_options.cpp
        mesh_order_command.cpp
        mesh_region_command.cpp
        mesh_solid_command.cpp
        mesh_surface_command.cpp
        mesh_sweep_command.cpp
        modify_commands.cpp
        nurbs_curve.cpp
        offset.cpp
        offset_commands.cpp
        plane_frame.cpp
        pline_command.cpp
        point_resolver.cpp
        region.cpp
        region_commands.cpp
        region_corners.cpp
        segment_contact.cpp
        solid.cpp
        solid_commands.cpp
        solid_record.cpp
        stroke_font.cpp
        surface_commands.cpp
        sweep.cpp
        transform.cpp
        trim_commands.cpp
        trim_extend.cpp
        ucs_commands.cpp
        ucs.cpp
    PUBLIC_DEPS
        Eigen3::Eigen
        tl::expected
    PRIVATE_DEPS
        ${FEMAPP_OCCT_LIBS}
        TBB::tbb)

target_include_directories(fem_geom SYSTEM PRIVATE "${OpenCASCADE_INCLUDE_DIR}")

# Private headers (detail/), also visible to the module's own unit tests.
target_include_directories(fem_geom PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
