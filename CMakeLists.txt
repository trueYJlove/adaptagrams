cmake_minimum_required(VERSION 3.16)
project(local_orthogonal_router LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(LOCALROUTE_BUILD_TESTS "Build unit tests and benchmarks" ON)
option(LOCALROUTE_BUILD_CANVAS_APP "Build Qt interactive canvas workbench application" ON)
option(LOCALROUTE_WERROR "Treat first-party compiler warnings as errors" OFF)

function(localroute_enable_warnings target_name)
    if(MSVC AND NOT CMAKE_CXX_COMPILER_FRONTEND_VARIANT STREQUAL "GNU")
        target_compile_options(${target_name} PRIVATE /W4)
        if(LOCALROUTE_WERROR)
            target_compile_options(${target_name} PRIVATE /WX)
        endif()
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra)
        if(LOCALROUTE_WERROR)
            target_compile_options(${target_name} PRIVATE -Werror)
        endif()
    endif()
endfunction()

find_package(Threads REQUIRED)

add_library(local_router STATIC
    src/lazy_hanan_a_star_solver.cc
    src/local_orthogonal_router.cc
    src/route_segment_editor.cc
    src/solder_joints.cc
    src/svg_exporter.cc
    src/channel_nudger.cc
    src/async_local_router.cc
    src/layered_layout.cc
    src/layered_layering.cc
    src/layered_placement.cc
    src/layered_channel_router.cc
    src/electrical_placement_solvers.cc
    src/electrical_steiner_net.cc
    src/electrical_net_routing.cc
    src/electrical_track_a_ladder.cc
    src/electrical_track_b_pivot.cc
    src/electrical_post_placement.cc
    src/electrical_layout.cc
    src/busbar_sld_substation.cc
    src/busbar_sld_pins.cc
    src/busbar_sld_ring_grid.cc
    src/busbar_sld_layout.cc
    src/hybrid_layout_coordinator.cc
    src/hybrid_layout_control_zone.cc
    src/hybrid_layout_corridor.cc
    src/topology_generator.cc
)
target_include_directories(local_router PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(local_router PUBLIC Threads::Threads)
localroute_enable_warnings(local_router)

if(LOCALROUTE_BUILD_CANVAS_APP AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modules/canvas_core/CMakeLists.txt")
    add_subdirectory(modules/canvas_core)
endif()

if(LOCALROUTE_BUILD_CANVAS_APP AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modules/canvas_render/CMakeLists.txt")
    add_subdirectory(modules/canvas_render)
endif()

if(LOCALROUTE_BUILD_CANVAS_APP AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modules/canvas_widgets/CMakeLists.txt")
    add_subdirectory(modules/canvas_widgets)
endif()

if(LOCALROUTE_BUILD_CANVAS_APP AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/apps/canvas_app/CMakeLists.txt")
    set(_canvas_config_files CanvasThemeConfig.json InteractionConfig.json)
    add_subdirectory(apps/canvas_app)
endif()

if(LOCALROUTE_BUILD_TESTS)
    enable_testing()
    add_executable(test_unit
        tests/local_router_test.cc
        tests/local_router_routing_test.cc
        tests/local_router_layered_test.cc
        tests/local_router_electrical_test.cc
        tests/local_router_busbar_test.cc
    )
    target_link_libraries(test_unit PRIVATE local_router)
    localroute_enable_warnings(test_unit)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/local_router_test.cc"
    )
    file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/tests/local_router_test.cc"
        _local_router_test_lines
        REGEX "^[ \t]*\\{\"[A-Za-z0-9_]+\","
    )
    foreach(_line IN LISTS _local_router_test_lines)
        if(_line MATCHES "^[ \t]*\\{\"([A-Za-z0-9_]+)\",")
            set(_t "${CMAKE_MATCH_1}")
            add_test(NAME local.${_t} COMMAND test_unit ${_t})
        endif()
    endforeach()

    # The internal polling deadline cannot cover a blocked Settle()/join.
    set_tests_properties(local.AsyncParallelChurnStressNoDeadlockOrCorrupt
        PROPERTIES TIMEOUT 60)

    add_executable(bench_large_scale tests/bench_large_scale.cc)
    target_link_libraries(bench_large_scale PRIVATE local_router)
    localroute_enable_warnings(bench_large_scale)

    if(TARGET canvas_app)
        foreach(_file IN LISTS _canvas_config_files)
            add_test(NAME canvas.config.${_file}
                COMMAND "${CMAKE_COMMAND}" -E compare_files
                    "${PROJECT_SOURCE_DIR}/config/${_file}"
                    "$<TARGET_FILE_DIR:canvas_app>/config/${_file}")
        endforeach()
    endif()

    if(TARGET canvas_core)
        add_executable(test_canvas_core tests/core/canvas_core_test.cc)
        target_link_libraries(test_canvas_core PRIVATE canvas_core)
        target_compile_definitions(test_canvas_core PRIVATE
            SHIPPED_THEME_PATH="${PROJECT_SOURCE_DIR}/config/CanvasThemeConfig.json")
        localroute_enable_warnings(test_canvas_core)
        add_test(NAME canvas.core COMMAND test_canvas_core)
    endif()

    if(TARGET canvas_render)
        add_executable(test_visual_golden tests/visual/visual_golden_test.cc)
        target_link_libraries(test_visual_golden PRIVATE canvas_render)
        localroute_enable_warnings(test_visual_golden)
        add_test(NAME canvas.visual_golden COMMAND test_visual_golden)
        set_tests_properties(canvas.visual_golden PROPERTIES
            ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
        )
    endif()

    if(TARGET canvas_widgets)
        add_executable(test_canvas_ui
            tests/ui/canvas_test_peer.cc
            tests/ui/ui_test_runner.cc
            tests/ui/ui_test_project_roundtrip.cc
            tests/ui/ui_test_annotation_links.cc
            tests/ui/ui_test_interactions.cc
            tests/ui/ui_test_layout_and_power.cc
            tests/ui/ui_test_batches12.cc
            tests/ui/ui_test_batch3.cc
            tests/ui/ui_test_reattach.cc
        )
        target_link_libraries(test_canvas_ui PRIVATE canvas_widgets)
        target_compile_definitions(test_canvas_ui PRIVATE
            "$<$<CONFIG:Release>:CANVAS_FIDELITY_RELEASE>"
        )
        localroute_enable_warnings(test_canvas_ui)
        add_test(NAME qt.ui_annotation_links COMMAND test_canvas_ui --annotation-links-only)
        add_test(NAME qt.ui_project_sessions COMMAND test_canvas_ui --project-sessions-only)
        add_test(NAME qt.ui_quick_insert COMMAND test_canvas_ui --quick-insert-only)
        add_test(NAME qt.ui_subsystem_port_move COMMAND test_canvas_ui --subsystem-port-move-only)
        set_tests_properties(qt.ui_annotation_links qt.ui_project_sessions
                             qt.ui_quick_insert qt.ui_subsystem_port_move PROPERTIES
            ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
            TIMEOUT 120
        )
        foreach(group IN ITEMS interactions layout_power batches12 batch3)
            add_test(NAME qt.ui_group_${group} COMMAND test_canvas_ui --group=${group})
            set_tests_properties(qt.ui_group_${group} PROPERTIES
                ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
                TIMEOUT 300
            )
        endforeach()
        add_test(NAME qt.ui_interactions COMMAND test_canvas_ui)
        set_tests_properties(qt.ui_interactions PROPERTIES
            ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
        )
        add_test(NAME qt.ui_interactions_hidpi COMMAND test_canvas_ui --hidpi=on)
        set_tests_properties(qt.ui_interactions_hidpi PROPERTIES
            ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
        )

        # Qt reads the global scale before QApplication is constructed.
        foreach(scale IN ITEMS 1 2)
            add_test(NAME qt.ui_marquee_${scale}x
                COMMAND test_canvas_ui --hidpi=on --marquee-only)
            set_tests_properties(qt.ui_marquee_${scale}x PROPERTIES
                ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_SCREEN_SCALE_FACTORS=1;QT_SCALE_FACTOR=${scale}"
            )
            add_test(NAME qt.ui_icons_${scale}x
                COMMAND test_canvas_ui --hidpi=on --icons-only)
            set_tests_properties(qt.ui_icons_${scale}x PROPERTIES
                ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_SCREEN_SCALE_FACTORS=1;QT_SCALE_FACTOR=${scale}"
            )
        endforeach()

        add_executable(bench_canvas_smoke
            tests/bench/canvas_bench_runner.cc
            tests/ui/canvas_test_peer.cc
        )
        target_link_libraries(bench_canvas_smoke PRIVATE canvas_widgets)
        localroute_enable_warnings(bench_canvas_smoke)
    endif()

    if(WIN32 AND (MSVC OR CMAKE_CXX_SIMULATE_ID STREQUAL "MSVC"))
        foreach(exe_target test_unit bench_large_scale test_canvas_core test_visual_golden test_canvas_ui bench_canvas_smoke)
            if(TARGET ${exe_target})
                target_link_options(${exe_target} PRIVATE "LINKER:/STACK:8388608")
            endif()
        endforeach()
    endif()

    # Never silently drop the repository gates on a machine without Python.
    find_package(Python3 3.8 COMPONENTS Interpreter REQUIRED)
    set(_graph "")
    foreach(_target IN ITEMS local_router canvas_core canvas_render canvas_widgets canvas_app)
        if(TARGET ${_target})
            string(APPEND _graph
                "${_target}|$<TARGET_PROPERTY:${_target},LINK_LIBRARIES>;"
                "$<TARGET_PROPERTY:${_target},INTERFACE_LINK_LIBRARIES>|"
                "$<TARGET_PROPERTY:${_target},SOURCE_DIR>|"
                "$<TARGET_PROPERTY:${_target},SOURCES>|"
                "$<TARGET_PROPERTY:${_target},INCLUDE_DIRECTORIES>;"
                "$<TARGET_PROPERTY:${_target},INTERFACE_INCLUDE_DIRECTORIES>\n")
        endif()
    endforeach()
    set(_graph_file "${CMAKE_CURRENT_BINARY_DIR}/layer-targets-$<CONFIG>.txt")
    file(GENERATE OUTPUT "${_graph_file}" CONTENT "${_graph}")
    set(_gate "${PROJECT_SOURCE_DIR}/scripts/check_repo_redlines.py")
    add_test(NAME repo.redlines COMMAND "${Python3_EXECUTABLE}" "${_gate}"
             --target-graph "${_graph_file}")
    if(CMAKE_GENERATOR STREQUAL "Ninja")
        add_test(NAME repo.compiled_layers COMMAND "${Python3_EXECUTABLE}" "${_gate}"
                 --target-graph "${_graph_file}" --ninja "${CMAKE_MAKE_PROGRAM}")
    endif()
    add_test(NAME repo.engineering COMMAND "${Python3_EXECUTABLE}"
             "${PROJECT_SOURCE_DIR}/tests/test_engineering.py")
    set_tests_properties(repo.engineering PROPERTIES
        ENVIRONMENT "LOCALROUTE_BENCH_EXE=$<TARGET_FILE:bench_large_scale>")
    add_test(NAME repo.core_registration COMMAND "${Python3_EXECUTABLE}"
             "${PROJECT_SOURCE_DIR}/tests/test_core_registration.py"
             "$<TARGET_FILE:test_unit>" "${CMAKE_CTEST_COMMAND}" "$<CONFIG>")
    set_tests_properties(repo.core_registration PROPERTIES
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}")
endif()
