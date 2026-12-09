find_package(Qt5 COMPONENTS Gui REQUIRED)

add_library(canvas_interaction STATIC
    include/canvas/interaction/builtin_tools.h
    include/canvas/interaction/canvas_test_driver.h
    include/canvas/interaction/input_events.h
    include/canvas/interaction/interaction_controller.h
    include/canvas/interaction/interaction_tool.h
    include/canvas/interaction/shortcut_registry.h
    src/canvas_test_driver.cc
    src/editing_tools.cc
    src/interaction_controller.cc
    src/selection_nav_tools.cc
    src/shortcut_registry.cc
)

target_include_directories(canvas_interaction PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(canvas_interaction PUBLIC
    canvas_core
    canvas_render
    Qt5::Gui
)
localroute_enable_warnings(canvas_interaction)
