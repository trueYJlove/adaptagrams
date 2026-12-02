set(CMAKE_AUTOMOC ON)
find_package(Qt5 COMPONENTS Widgets REQUIRED)

add_library(canvas_ui_lib STATIC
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
    interaction_config.h
    theme_tokens.h
    canvas_geometry.h
    library_widget.h
    library_widget.cc
    model_browser_widget.h
    model_browser_widget.cc
    property_inspector_widget.h
    property_inspector_widget.cc
)

target_link_libraries(canvas_ui_lib PUBLIC
    local_router
    canvas_core
    canvas_render
    canvas_interaction
    Qt5::Widgets
)

target_include_directories(canvas_ui_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/tests
)

if(WIN32)
    add_executable(qt_demo WIN32 main.cc)
    target_link_libraries(qt_demo PRIVATE canvas_ui_lib Qt5::WinMain)
    add_executable(canvas_app WIN32 main.cc)
    target_link_libraries(canvas_app PRIVATE canvas_ui_lib Qt5::WinMain)
else()
    add_executable(qt_demo main.cc)
    target_link_libraries(qt_demo PRIVATE canvas_ui_lib)
    add_executable(canvas_app main.cc)
    target_link_libraries(canvas_app PRIVATE canvas_ui_lib)
endif()
