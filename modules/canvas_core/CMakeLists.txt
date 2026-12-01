set(CMAKE_AUTOMOC ON)
find_package(Qt5 COMPONENTS Core REQUIRED)

add_library(canvas_core STATIC
    include/canvas/core/block_registry.h
    include/canvas/core/canvas_document.h
    include/canvas/core/canvas_geometry_core.h
    include/canvas/core/canvas_model.h
    include/canvas/core/command_engine.h
    include/canvas/core/config_service.h
    include/canvas/core/interaction_config.h
    include/canvas/core/model_serializer.h
    include/canvas/core/preserve_alignment_solver.h
    include/canvas/core/selection_model.h
    include/canvas/core/snap_engine.h
    include/canvas/core/spatial_scene_index.h
    include/canvas/core/symbol_evaluator.h
    include/canvas/core/theme_config.h
    src/block_registry.cc
    src/canvas_document.cc
    src/canvas_model.cc
    src/command_engine.cc
    src/config_service.cc
    src/model_serializer.cc
    src/preserve_alignment_solver.cc
    src/selection_model.cc
    src/snap_engine.cc
    src/spatial_scene_index.cc
    src/symbol_evaluator.cc
)

target_include_directories(canvas_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(canvas_core PUBLIC
    local_router
    Qt5::Core
)
