set(CMAKE_AUTOMOC ON)
find_package(Qt5 COMPONENTS Core REQUIRED)

add_library(canvas_core STATIC
    include/canvas/core/theme_config.h
    include/canvas/core/interaction_config.h
    include/canvas/core/config_service.h
    src/config_service.cc
)

target_include_directories(canvas_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(canvas_core PUBLIC
    local_router
    Qt5::Core
)
