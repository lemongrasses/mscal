# gui/workbench — native workbench shell (M5f+).

find_package(imgui CONFIG REQUIRED)
find_package(implot CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)
find_package(OpenCV CONFIG REQUIRED)
find_package(OpenGL REQUIRED)
# M6j6: native file/folder dialogs (NFD-Extended, vcpkg port
# nativefiledialog-extended). Disable with -DMSCAL_WITH_NATIVE_FILE_DIALOGS=OFF
# to build the GUI with manual path entry only.
if(MSCAL_WITH_NATIVE_FILE_DIALOGS)
  find_package(nfd CONFIG REQUIRED)
endif()
if(TARGET yaml-cpp::yaml-cpp)
  set(MSCAL_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(MSCAL_YAML_CPP_TARGET yaml-cpp)
endif()

add_library(mscal_gui_workbench STATIC
  workbench_shell.cpp
  workbench_status.cpp
  artifact_bundle_loader.cpp
  artifact_bundle_model.cpp
  camera_panel.cpp
  camera_view_table.cpp
  artifact_load_ux.cpp
  artifact_residual_discovery.cpp
  camera_calibration_report_discovery.cpp
  camera_calibration_report_loader.cpp
  session_file_loader.cpp
  session_file_writer.cpp
  camera_overlay_session_status.cpp
  camera_overlay_model.cpp
  camera_target_observations_loader.cpp
  camera_image_loader.cpp
  camera_image_texture.cpp
  camera_overlay_draw.cpp
  camera_overlay_association.cpp
  camera_overlay_consistency.cpp
  camera_residual_artifact_loader.cpp
  camera_residual_association.cpp
  imu_panel.cpp
  allan_plot.cpp
  ui_util.cpp
  camera_data_source_panel.cpp
  camera_target_observation_panel.cpp
  camera_coverage_guidance.cpp
  camera_preflight_panel.cpp
  camera_detector_execution.cpp
  camera_workflow_config.cpp
  camera_guided_workflow.cpp
  camera_cli_utils.cpp
  camera_calibration_run.cpp
  imu_raw_preview.cpp
  imu_guided_workflow.cpp
  imu_allan_curve_preview.cpp
  imu_calibration_execution.cpp
  unified_workflow_summary.cpp
  native_file_dialog.cpp
  frame_capture.cpp
  camera_live_capture.cpp
  imu_live_capture.cpp
  camera_opencv_live_capture.cpp
  imu_serial_live_capture.cpp
  camera_basler_pylon_live_capture.cpp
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
    mscal::calibration::camera_intrinsics
    mscal::adapters::common
    mscal::adapters::imu_csv
    mscal::adapters::euroc_camera
    mscal::adapters::camera_image_folder
    mscal::sources::live_common
    mscal::sources::live_fakes
    mscal::sources::live_recording
    imgui::imgui
    implot::implot
    ${MSCAL_YAML_CPP_TARGET}
    opencv_core
    opencv_imgcodecs
    opencv_imgproc
    OpenGL::GL
)

if(MSCAL_WITH_NATIVE_FILE_DIALOGS)
  target_link_libraries(mscal_gui_workbench PRIVATE nfd::nfd)
endif()

# M8f: OpenCV VideoCapture live Camera backend. camera_opencv_live_capture.cpp
# always compiles (see its top-of-file #if MSCAL_WITH_OPENCV_CAMERA_BACKEND);
# it links the backend library only when the flag -- and therefore the
# target -- actually exists.
if(MSCAL_WITH_OPENCV_CAMERA_BACKEND AND TARGET mscal_sources_live_opencv)
  target_link_libraries(mscal_gui_workbench PRIVATE mscal::sources::live_opencv)
endif()

# M8g: POSIX serial (UART) live IMU backend. imu_serial_live_capture.cpp
# always compiles (see its top-of-file #if MSCAL_WITH_SERIAL_IMU_BACKEND); it
# links the backend library only when the flag -- and therefore the target --
# actually exists.
if(MSCAL_WITH_SERIAL_IMU_BACKEND AND TARGET mscal_sources_live_serial_imu)
  target_link_libraries(mscal_gui_workbench PRIVATE mscal::sources::live_serial_imu)
endif()

# M8h: Basler pylon live Camera backend. camera_basler_pylon_live_capture.cpp
# always compiles (its top-of-file #if MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND
# guards the real impl, safe stub otherwise); it links the backend library
# only when the flag -- and therefore the target -- actually exists.
if(MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND AND
   TARGET mscal_sources_live_basler_pylon)
  target_link_libraries(mscal_gui_workbench PRIVATE
    mscal::sources::live_basler_pylon)
endif()
