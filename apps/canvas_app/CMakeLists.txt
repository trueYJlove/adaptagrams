find_package(Qt5 COMPONENTS Widgets REQUIRED)

if(WIN32)
    add_executable(canvas_app WIN32 main.cc)
    target_link_libraries(canvas_app PRIVATE canvas_widgets Qt5::WinMain)
else()
    add_executable(canvas_app main.cc)
    target_link_libraries(canvas_app PRIVATE canvas_widgets)
endif()
