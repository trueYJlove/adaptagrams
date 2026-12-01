set(CMAKE_AUTOMOC ON)
find_package(Qt5 COMPONENTS Widgets REQUIRED)

set(QT_DEMO_SOURCES
    main.cc
    main_window.h
    main_window.cc
    canvas_widget.h
    canvas_widget.cc
    canvas_commands.h
    canvas_commands.cc
    canvas_cursors.h
    canvas_cursors.cc
    canvas_overlays.h
    canvas_overlays.cc
    canvas_navigation.cc
    canvas_hit_test.cc
    canvas_snapping.cc
    canvas_wiring.cc
    canvas_renderer.cc
    canvas_events.cc
    canvas_inline_editor.cc
    canvas_smoke_support.cc
    canvas_model.h
    canvas_model.cc
    interaction_config.h
    theme_tokens.h
    canvas_geometry.h
    library_widget.h
    library_widget.cc
)

if(WIN32)
    add_executable(qt_demo WIN32 ${QT_DEMO_SOURCES})
    target_link_libraries(qt_demo PRIVATE local_router Qt5::Widgets Qt5::WinMain)
else()
    add_executable(qt_demo ${QT_DEMO_SOURCES})
    target_link_libraries(qt_demo PRIVATE local_router Qt5::Widgets)
endif()

target_include_directories(qt_demo PRIVATE
    ${PROJECT_SOURCE_DIR}/tests
)

if(LOCALROUTE_BUILD_TESTS)
    add_test(NAME qt.ui_interactions COMMAND qt_demo --ui-tests)
    set_tests_properties(qt.ui_interactions PROPERTIES
        ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
    )
endif()
