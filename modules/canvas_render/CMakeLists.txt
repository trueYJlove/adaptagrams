find_package(Qt5 COMPONENTS Gui REQUIRED)

add_library(canvas_render STATIC
    include/canvas/render/block_symbol_painter.h
    include/canvas/render/render_cache_manager.h
    include/canvas/render/render_pass.h
    include/canvas/render/render_passes.h
    include/canvas/render/tunnel_crossing_math.h
    include/canvas/render/viewport_camera.h
    src/block_annotation_pass.cc
    src/block_symbol_painter.cc
    src/overlay_passes.cc
    src/physical_symbol_painter.cc
    src/render_cache_manager.cc
    src/render_passes.cc
    src/signal_crossing_pass.cc
    src/render_pipeline.cc
    src/tunnel_crossing_math.cc
    src/viewport_camera.cc
)

target_include_directories(canvas_render PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(canvas_render PUBLIC
    canvas_core
    Qt5::Gui
)
localroute_enable_warnings(canvas_render)
