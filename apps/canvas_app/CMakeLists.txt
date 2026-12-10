find_package(Qt5 COMPONENTS Widgets REQUIRED)

if(WIN32)
    add_executable(canvas_app WIN32 main.cc)
    target_link_libraries(canvas_app PRIVATE canvas_widgets Qt5::WinMain)
    if(MSVC OR CMAKE_CXX_SIMULATE_ID STREQUAL "MSVC")
        target_link_options(canvas_app PRIVATE "LINKER:/STACK:8388608")
    endif()
else()
    add_executable(canvas_app main.cc)
    target_link_libraries(canvas_app PRIVATE canvas_widgets)
endif()
localroute_enable_warnings(canvas_app)

add_custom_command(
    TARGET canvas_app POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_SOURCE_DIR}/config"
            "$<TARGET_FILE_DIR:canvas_app>/config"
    COMMENT "Syncing runtime config directory next to canvas_app"
)
