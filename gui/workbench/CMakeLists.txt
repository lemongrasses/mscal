# gui/workbench — native workbench shell (M5f+).

find_package(imgui CONFIG REQUIRED)
find_package(implot CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(MSCAL_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(MSCAL_YAML_CPP_TARGET yaml-cpp)
endif()

add_library(mscal_gui_workbench STATIC
  workbench_shell.cpp
  artifact_bundle_loader.cpp
  artifact_bundle_model.cpp
  camera_panel.cpp
  camera_view_table.cpp
  artifact_load_ux.cpp
  camera_overlay_model.cpp
  camera_target_observations_loader.cpp
  imu_panel.cpp
  allan_plot.cpp
  ui_util.cpp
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
    implot::implot
    ${MSCAL_YAML_CPP_TARGET}
)
