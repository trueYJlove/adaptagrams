set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
find_package(Qt5 COMPONENTS Widgets Svg REQUIRED)

add_library(canvas_widgets STATIC
    main_window.h
    main_window.cc
    main_window_menus.cc
    canvas_widget.h
    canvas_widget_types.h
    canvas_widget.cc
    canvas_presets.cc
    canvas_presets_electrical.cc
    canvas_config_and_modes.cc
    canvas_preset_real_grid.cc
    canvas_preset_real_grid_data.h
    canvas_preset_real_grid_data.cc
    canvas_edit_commands.cc
    canvas_editing.cc
    canvas_model_ops.cc
    canvas_cache_ops.cc
    canvas_commands.h
    canvas_commands.cc
    canvas_cursors.h
    canvas_cursors.cc
    canvas_overlays.h
    canvas_overlay_bars.cc
    canvas_overlay_widgets.cc
    canvas_overlay_dialogs.cc
    canvas_navigation.cc
    canvas_selection_nav.cc
    canvas_hit_test.cc
    canvas_snapping.cc
    canvas_wiring_drag.cc
    canvas_wiring_heal.cc
    canvas_wiring_commit.cc
    canvas_render_helpers.h
    canvas_render_pipeline_host.cc
    canvas_render_signals.cc
    canvas_render_signal_crossings.cc
    canvas_render_signal_badges.cc
    canvas_render_blocks.cc
    canvas_render_overlays.cc
    canvas_action_bar.cc
    canvas_dialogs_and_ports.cc
    canvas_mouse_press.cc
    canvas_mouse_press_primary.cc
    canvas_mouse_move.cc
    canvas_mouse_release.cc
    canvas_keyboard.cc
    canvas_dnd_and_menu.cc
    canvas_inline_editor.cc
    canvas_smoke_support.cc
    canvas_model.h
    interaction_config.h
    theme_tokens.h
    ui_icons.h
    ui_icons.cc
    resources/workbench_icons.qrc
    canvas_geometry.h
    library_widget.h
    library_widget.cc
    model_browser_widget.h
    model_browser_widget.cc
    property_inspector_widget.h
    property_inspector_widget.cc
)

target_link_libraries(canvas_widgets PUBLIC
    local_router
    canvas_core
    canvas_render
    canvas_interaction
    Qt5::Widgets
    Qt5::Svg
)

target_include_directories(canvas_widgets PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
localroute_enable_warnings(canvas_widgets)
