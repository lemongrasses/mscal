# gui/workbench — native workbench shell (M5f+).

find_package(imgui CONFIG REQUIRED)

add_library(mscal_gui_workbench STATIC
  workbench_shell.cpp
)
add_library(mscal::gui::workbench ALIAS mscal_gui_workbench)

target_include_directories(mscal_gui_workbench
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)

target_link_libraries(mscal_gui_workbench
  PUBLIC
    mscal::core
  PRIVATE
    mscal::options
    imgui::imgui
)
