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

# JSON-only changes must reach even a targeted incremental build. Resolve
# TARGET_FILE_DIR at generation time: using it directly on a prerequisite
# would cause a target dependency cycle on CMake 3.16 (before CMP0112).
set(_sync_config "${CMAKE_CURRENT_BINARY_DIR}/sync-config-$<CONFIG>.cmake")
set(_sync_commands "")
foreach(_file IN LISTS _canvas_config_files)
    string(APPEND _sync_commands
        "configure_file([[${CMAKE_SOURCE_DIR}/config/${_file}]] "
        "[[$<TARGET_FILE_DIR:canvas_app>/config/${_file}]] COPYONLY)\n")
endforeach()
file(GENERATE OUTPUT "${_sync_config}" CONTENT "${_sync_commands}")
add_custom_target(canvas_app_config
    COMMAND "${CMAKE_COMMAND}" -P "${_sync_config}"
    COMMENT "Syncing runtime config next to canvas_app"
    VERBATIM)
add_dependencies(canvas_app canvas_app_config)
