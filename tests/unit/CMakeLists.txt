#-----------------------------------------------------------------------------
# tests/unit/CMakeLists.txt — Wave 0b core type + YAML I/O unit tests.
#
# Every test is a standalone executable linking mscal_core. Failure is
# reported via non-zero exit; PASS / FAIL banners go to stdout / stderr.
#-----------------------------------------------------------------------------

# A handful of tests below include OpenCV headers directly (to generate
# fixture images); every leaf CMakeLists.txt in this repo that needs OpenCV
# headers calls find_package() itself (see backends/opencv_intrinsics,
# sources/live_recording, gui/workbench) rather than relying on directory
# inheritance from an unrelated subdirectory.
find_package(OpenCV CONFIG REQUIRED)

function(mscal_add_unit_test name source)
  set(extra_libs ${ARGN})
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE mscal_core mscal::options ${extra_libs})
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  target_compile_features(${name} PRIVATE cxx_std_20)
  add_test(NAME ${name} COMMAND ${name})
  set_tests_properties(${name} PROPERTIES LABELS "unit;core")
endfunction()

mscal_add_unit_test(unit_core_status  test_core_status.cpp)
mscal_add_unit_test(unit_time         test_time.cpp)
mscal_add_unit_test(unit_geometry     test_geometry.cpp)
mscal_add_unit_test(unit_sensors      test_sensors.cpp)
mscal_add_unit_test(unit_targets      test_targets.cpp)
mscal_add_unit_test(unit_calibration  test_calibration.cpp)
mscal_add_unit_test(unit_yaml_io      test_yaml_io.cpp)
mscal_add_unit_test(unit_path_utils   test_path_utils.cpp)
mscal_add_unit_test(unit_imu_csv      test_imu_csv.cpp
                    mscal::adapters::imu_csv)
mscal_add_unit_test(unit_euroc_imu_adapter test_euroc_imu_adapter.cpp
                    mscal::adapters::euroc_imu
                    mscal::adapters::imu_csv)
mscal_add_unit_test(unit_adapter_common test_adapter_common.cpp
                    mscal::adapters::common
                    mscal::adapters::imu_csv)
mscal_add_unit_test(unit_allan_variance test_allan_variance.cpp
                    mscal::backend::allan_variance)
mscal_add_unit_test(unit_imu_calibration test_imu_calibration.cpp
                    mscal::calibration::imu_calibration)
mscal_add_unit_test(unit_camera_adapter_common test_camera_adapter_common.cpp
                    mscal::adapters::common)
mscal_add_unit_test(unit_camera_image_folder test_camera_image_folder.cpp
                    mscal::adapters::camera_image_folder)
mscal_add_unit_test(unit_euroc_camera_adapter test_euroc_camera_adapter.cpp
                    mscal::adapters::euroc_camera
                    mscal::adapters::camera_image_folder)
mscal_add_unit_test(unit_camera_diagnostics test_camera_diagnostics.cpp
                    mscal::adapters::camera_image_folder
                    mscal::adapters::common)
mscal_add_unit_test(unit_target_detector_common test_target_detector_common.cpp
                    mscal::backend::target_detection)
mscal_add_unit_test(unit_target_config_yaml test_target_config_yaml.cpp
                    mscal::backend::target_detection)
target_compile_definitions(unit_target_config_yaml PRIVATE
  MSCAL_TEST_FIXTURE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../fixtures")
mscal_add_unit_test(unit_opencv_checkerboard_detector
                    test_opencv_checkerboard_detector.cpp
                    mscal::backend::opencv_detectors)
mscal_add_unit_test(unit_camera_intrinsics_solver_common
                    test_camera_intrinsics_solver_common.cpp
                    mscal::calibration::camera_intrinsics)
mscal_add_unit_test(unit_opencv_camera_intrinsics_solver
                    test_opencv_camera_intrinsics_solver.cpp
                    mscal::backend::opencv_intrinsics)
mscal_add_unit_test(unit_aprilgrid_object_points
                    test_aprilgrid_object_points.cpp
                    mscal::calibration::camera_intrinsics)
mscal_add_unit_test(unit_target_observations_reader
                    test_target_observations_reader.cpp
                    mscal::calibration::camera_intrinsics)
target_compile_definitions(unit_target_observations_reader PRIVATE
  MSCAL_TEST_FIXTURE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../fixtures")
mscal_add_unit_test(unit_target_observations_writer
                    test_target_observations_writer.cpp
                    mscal::calibration::camera_intrinsics)
target_compile_definitions(unit_target_observations_writer PRIVATE
  MSCAL_TEST_FIXTURE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../fixtures")
mscal_add_unit_test(unit_target_observation_selector
                    test_target_observation_selector.cpp
                    mscal::calibration::camera_intrinsics)
target_compile_definitions(unit_target_observation_selector PRIVATE
  MSCAL_TEST_FIXTURE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../fixtures")
mscal_add_unit_test(unit_camera_intrinsics_result_yaml
                    test_camera_intrinsics_result_yaml.cpp
                    mscal::calibration::camera_intrinsics)
mscal_add_unit_test(unit_camera_intrinsics_quality
                    test_camera_intrinsics_quality.cpp
                    mscal::calibration::camera_intrinsics)
mscal_add_unit_test(unit_camera_quality_diagnostics
                    test_camera_quality_diagnostics.cpp
                    mscal::calibration::camera_intrinsics)
mscal_add_unit_test(unit_camera_dataset_preflight
                    test_camera_dataset_preflight.cpp
                    mscal::calibration::camera_intrinsics)
mscal_add_unit_test(unit_opencv_image_sharpness
                    test_opencv_image_sharpness.cpp
                    mscal::backend::opencv_detectors)
mscal_add_unit_test(unit_camera_reprojection_report
                    test_camera_reprojection_report.cpp
                    mscal::backend::opencv_intrinsics)
mscal_add_unit_test(unit_opencv_camera_reprojection_residuals
                    test_opencv_camera_reprojection_residuals.cpp
                    mscal::backend::opencv_intrinsics)
mscal_add_unit_test(unit_camera_reprojection_residuals_yaml
                    test_camera_reprojection_residuals_yaml.cpp
                    mscal::calibration::camera_intrinsics)
mscal_add_unit_test(unit_camera_calibration_report_markdown
                    test_camera_calibration_report_markdown.cpp
                    mscal::calibration::camera_intrinsics)

# M8b: live-source contracts, delivery, timestamps, manifests, and fakes.
mscal_add_unit_test(unit_live_source_state test_live_source_state.cpp
                    mscal::sources::live_common)
mscal_add_unit_test(unit_live_timestamp test_live_timestamp.cpp
                    mscal::sources::live_common)
mscal_add_unit_test(unit_live_delivery test_live_delivery.cpp
                    mscal::sources::live_common)
mscal_add_unit_test(unit_live_source_manifest test_live_source_manifest.cpp
                    mscal::sources::live_common)
mscal_add_unit_test(unit_live_fake_camera test_live_fake_camera.cpp
                    mscal::sources::live_fakes)
mscal_add_unit_test(unit_live_fake_imu test_live_fake_imu.cpp
                    mscal::sources::live_fakes)
set_tests_properties(
  unit_live_source_state unit_live_timestamp unit_live_delivery
  unit_live_source_manifest unit_live_fake_camera unit_live_fake_imu
  PROPERTIES LABELS "unit;live_source")

# M8c: live Camera recording pipeline + keystone image-folder replay E2E.
mscal_add_unit_test(unit_live_camera_recording
                    test_live_camera_recording.cpp
                    mscal::sources::live_recording
                    mscal::sources::live_fakes)
mscal_add_unit_test(unit_live_camera_recording_replay
                    test_live_camera_recording_replay.cpp
                    mscal::sources::live_recording
                    mscal::sources::live_fakes
                    mscal::adapters::camera_image_folder
                    mscal::adapters::common
                    mscal::backend::opencv_detectors)
set_tests_properties(
  unit_live_camera_recording unit_live_camera_recording_replay
  PROPERTIES LABELS "unit;live_source;live_recording")

# M8f: OpenCV VideoCapture live Camera backend (generic smoke-test backend;
# no physical camera required -- deterministic image-sequence fixture).
if(MSCAL_WITH_OPENCV_CAMERA_BACKEND AND TARGET mscal_sources_live_opencv)
  mscal_add_unit_test(unit_opencv_live_camera_source
                      test_opencv_live_camera_source.cpp
                      mscal::sources::live_opencv
                      mscal::sources::live_recording
                      mscal::adapters::camera_image_folder
                      mscal::adapters::common
                      opencv_imgcodecs
                      opencv_core)
  set_tests_properties(unit_opencv_live_camera_source PROPERTIES
    LABELS "unit;live_source;opencv_camera_backend")
endif()

# M8g: POSIX serial (UART) live IMU backend (speaks the existing canonical
# CSV grammar; no real serial hardware required -- deterministic
# newline-delimited CSV fixture file).
if(MSCAL_WITH_SERIAL_IMU_BACKEND AND TARGET mscal_sources_live_serial_imu)
  mscal_add_unit_test(unit_serial_live_imu_source
                      test_serial_live_imu_source.cpp
                      mscal::sources::live_serial_imu
                      mscal::sources::live_recording
                      mscal::adapters::imu_csv
                      mscal::adapters::common)
  set_tests_properties(unit_serial_live_imu_source PROPERTIES
    LABELS "unit;live_source;serial_imu_backend")
endif()

# M8h: Basler pylon production live Camera backend. No physical camera
# required -- driven against pylon's camera EMULATOR transport via the
# PYLON_CAMEMU environment variable (+ the SDK lib/GenTL runtime paths),
# supplied here so the test loads the emulator producer without a manual
# `source pylon-setup-env.sh`.
if(MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND AND
   TARGET mscal_sources_live_basler_pylon)
  find_package(PylonSdk REQUIRED)
  mscal_add_unit_test(unit_pylon_live_camera_source
                      test_pylon_live_camera_source.cpp
                      mscal::sources::live_basler_pylon
                      mscal::sources::live_recording
                      mscal::adapters::camera_image_folder
                      mscal::adapters::common
                      opencv_imgcodecs
                      opencv_core)
  set_tests_properties(unit_pylon_live_camera_source PROPERTIES
    LABELS "unit;live_source;basler_pylon_camera_backend"
    ENVIRONMENT
      "PYLON_CAMEMU=2;LD_LIBRARY_PATH=${PylonSdk_LIBDIR};GENICAM_GENTL64_PATH=${PylonSdk_GENTL64_PATH}")
endif()

# M8d: live IMU recording pipeline + keystone imu_csv replay E2E.
mscal_add_unit_test(unit_live_imu_recording
                    test_live_imu_recording.cpp
                    mscal::sources::live_recording
                    mscal::sources::live_fakes)
mscal_add_unit_test(unit_live_imu_recording_replay
                    test_live_imu_recording_replay.cpp
                    mscal::sources::live_recording
                    mscal::sources::live_fakes
                    mscal::adapters::imu_csv
                    mscal::adapters::common)
set_tests_properties(
  unit_live_imu_recording unit_live_imu_recording_replay
  PROPERTIES LABELS "unit;live_source;live_recording")

if(MSCAL_WITH_APRILGRID AND TARGET mscal_backend_apriltag_detector)
  mscal_add_unit_test(unit_apriltag_detector_backend
                      test_apriltag_detector_backend.cpp
                      mscal::backend::apriltag_detector
                      mscal::backend::opencv_detectors)
  target_compile_definitions(unit_apriltag_detector_backend PRIVATE
    MSCAL_TEST_FIXTURE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../fixtures")
  set_tests_properties(unit_apriltag_detector_backend PROPERTIES
    LABELS "unit;aprilgrid")
endif()

if(MSCAL_WITH_GUI AND TARGET mscal_gui_workbench)
  add_executable(unit_artifact_bundle_loader test_artifact_bundle_loader.cpp)
  target_link_libraries(unit_artifact_bundle_loader PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_artifact_bundle_loader PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_artifact_bundle_loader PRIVATE cxx_std_20)
  add_test(NAME unit_artifact_bundle_loader
           COMMAND unit_artifact_bundle_loader ${CMAKE_SOURCE_DIR})
  set_tests_properties(unit_artifact_bundle_loader PROPERTIES
    LABELS "unit;gui")

  add_executable(unit_allan_plot test_allan_plot.cpp)
  target_link_libraries(unit_allan_plot PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_allan_plot PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_allan_plot PRIVATE cxx_std_20)
  add_test(NAME unit_allan_plot COMMAND unit_allan_plot ${CMAKE_SOURCE_DIR})
  set_tests_properties(unit_allan_plot PROPERTIES LABELS "unit;gui")

  add_executable(unit_artifact_load_ux test_artifact_load_ux.cpp)
  target_link_libraries(unit_artifact_load_ux PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_artifact_load_ux PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_artifact_load_ux PRIVATE cxx_std_20)
  add_test(NAME unit_artifact_load_ux COMMAND unit_artifact_load_ux)
  set_tests_properties(unit_artifact_load_ux PROPERTIES LABELS "unit;gui")

  add_executable(unit_camera_target_observations_loader
                 test_camera_target_observations_loader.cpp)
  target_link_libraries(unit_camera_target_observations_loader PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_camera_target_observations_loader PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_camera_target_observations_loader PRIVATE
    cxx_std_20)
  add_test(NAME unit_camera_target_observations_loader
           COMMAND unit_camera_target_observations_loader ${CMAKE_SOURCE_DIR})
  set_tests_properties(unit_camera_target_observations_loader PROPERTIES
    LABELS "unit;gui")

  add_executable(unit_camera_overlay_session_status
                 test_camera_overlay_session_status.cpp)
  target_link_libraries(unit_camera_overlay_session_status PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_camera_overlay_session_status PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_camera_overlay_session_status PRIVATE cxx_std_20)
  add_test(NAME unit_camera_overlay_session_status
           COMMAND unit_camera_overlay_session_status)
  set_tests_properties(unit_camera_overlay_session_status PROPERTIES
    LABELS "unit;gui")

  add_executable(unit_artifact_residual_discovery
                 test_artifact_residual_discovery.cpp)
  target_link_libraries(unit_artifact_residual_discovery PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_artifact_residual_discovery PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_artifact_residual_discovery PRIVATE cxx_std_20)
  add_test(NAME unit_artifact_residual_discovery
           COMMAND unit_artifact_residual_discovery ${CMAKE_SOURCE_DIR})
  set_tests_properties(unit_artifact_residual_discovery PROPERTIES
    LABELS "unit;gui")

  add_executable(unit_camera_residual_artifact_loader
                 test_camera_residual_artifact_loader.cpp)
  target_link_libraries(unit_camera_residual_artifact_loader PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_camera_residual_artifact_loader PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_camera_residual_artifact_loader PRIVATE
    cxx_std_20)
  add_test(NAME unit_camera_residual_artifact_loader
           COMMAND unit_camera_residual_artifact_loader ${CMAKE_SOURCE_DIR})
  set_tests_properties(unit_camera_residual_artifact_loader PROPERTIES
    LABELS "unit;gui")

  add_executable(unit_camera_calibration_report_loader
                 test_camera_calibration_report_loader.cpp)
  target_link_libraries(unit_camera_calibration_report_loader PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_camera_calibration_report_loader PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_camera_calibration_report_loader PRIVATE
    cxx_std_20)
  add_test(NAME unit_camera_calibration_report_loader
           COMMAND unit_camera_calibration_report_loader ${CMAKE_SOURCE_DIR})
  set_tests_properties(unit_camera_calibration_report_loader PROPERTIES
    LABELS "unit;gui")

  add_executable(unit_session_file_loader test_session_file_loader.cpp)
  target_link_libraries(unit_session_file_loader PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_session_file_loader PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_session_file_loader PRIVATE cxx_std_20)
  add_test(NAME unit_session_file_loader
           COMMAND unit_session_file_loader ${CMAKE_SOURCE_DIR})
  set_tests_properties(unit_session_file_loader PROPERTIES LABELS "unit;gui")

  add_executable(unit_session_file_writer test_session_file_writer.cpp)
  target_link_libraries(unit_session_file_writer PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_session_file_writer PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_session_file_writer PRIVATE cxx_std_20)
  add_test(NAME unit_session_file_writer
           COMMAND unit_session_file_writer ${CMAKE_SOURCE_DIR})
  set_tests_properties(unit_session_file_writer PROPERTIES LABELS "unit;gui")

  add_executable(unit_camera_image_loader test_camera_image_loader.cpp)
  target_link_libraries(unit_camera_image_loader PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_camera_image_loader PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_camera_image_loader PRIVATE cxx_std_20)
  add_test(NAME unit_camera_image_loader
           COMMAND unit_camera_image_loader ${CMAKE_SOURCE_DIR})
  set_tests_properties(unit_camera_image_loader PROPERTIES LABELS "unit;gui")

  add_executable(unit_camera_overlay_draw test_camera_overlay_draw.cpp)
  target_link_libraries(unit_camera_overlay_draw PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_camera_overlay_draw PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_camera_overlay_draw PRIVATE cxx_std_20)
  add_test(NAME unit_camera_overlay_draw COMMAND unit_camera_overlay_draw)
  set_tests_properties(unit_camera_overlay_draw PROPERTIES LABELS "unit;gui")

  add_executable(unit_camera_residual_overlay_draw
                 test_camera_residual_overlay_draw.cpp)
  target_link_libraries(unit_camera_residual_overlay_draw PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_camera_residual_overlay_draw PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_camera_residual_overlay_draw PRIVATE cxx_std_20)
  add_test(NAME unit_camera_residual_overlay_draw
           COMMAND unit_camera_residual_overlay_draw)
  set_tests_properties(unit_camera_residual_overlay_draw PROPERTIES
    LABELS "unit;gui")

  add_executable(unit_camera_overlay_association
                 test_camera_overlay_association.cpp)
  target_link_libraries(unit_camera_overlay_association PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_camera_overlay_association PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_camera_overlay_association PRIVATE cxx_std_20)
  add_test(NAME unit_camera_overlay_association
           COMMAND unit_camera_overlay_association ${CMAKE_SOURCE_DIR})
  set_tests_properties(unit_camera_overlay_association PROPERTIES
    LABELS "unit;gui")

  add_executable(unit_camera_overlay_consistency
                 test_camera_overlay_consistency.cpp)
  target_link_libraries(unit_camera_overlay_consistency PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_camera_overlay_consistency PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_camera_overlay_consistency PRIVATE cxx_std_20)
  add_test(NAME unit_camera_overlay_consistency
           COMMAND unit_camera_overlay_consistency)
  set_tests_properties(unit_camera_overlay_consistency PROPERTIES
    LABELS "unit;gui")

  add_executable(unit_camera_guided_workflow
                 test_camera_guided_workflow.cpp)
  target_link_libraries(unit_camera_guided_workflow PRIVATE
    mscal::gui::workbench
    mscal::options
    mscal::backend::target_detection
    opencv_core
    opencv_imgcodecs)
  target_include_directories(unit_camera_guided_workflow PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_camera_guided_workflow PRIVATE cxx_std_20)
  target_compile_definitions(unit_camera_guided_workflow PRIVATE
    MSCAL_TEST_FIXTURE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../fixtures")
  add_test(NAME unit_camera_guided_workflow
           COMMAND unit_camera_guided_workflow)
  set_tests_properties(unit_camera_guided_workflow PROPERTIES
    LABELS "unit;gui")

  add_executable(unit_imu_guided_workflow
                 test_imu_guided_workflow.cpp)
  target_link_libraries(unit_imu_guided_workflow PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_imu_guided_workflow PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_imu_guided_workflow PRIVATE cxx_std_20)
  add_test(NAME unit_imu_guided_workflow
           COMMAND unit_imu_guided_workflow)
  set_tests_properties(unit_imu_guided_workflow PROPERTIES
    LABELS "unit;gui")

  # M8e: guided Live Camera/IMU capture controllers (deterministic fakes).
  add_executable(unit_camera_live_capture test_camera_live_capture.cpp)
  target_link_libraries(unit_camera_live_capture PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_camera_live_capture PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_camera_live_capture PRIVATE cxx_std_20)
  add_test(NAME unit_camera_live_capture COMMAND unit_camera_live_capture)
  set_tests_properties(unit_camera_live_capture PROPERTIES
    LABELS "unit;gui;live_source")

  add_executable(unit_imu_live_capture test_imu_live_capture.cpp)
  target_link_libraries(unit_imu_live_capture PRIVATE
    mscal::gui::workbench
    mscal::options)
  target_include_directories(unit_imu_live_capture PRIVATE
    ${CMAKE_SOURCE_DIR}/gui)
  target_compile_features(unit_imu_live_capture PRIVATE cxx_std_20)
  add_test(NAME unit_imu_live_capture COMMAND unit_imu_live_capture)
  set_tests_properties(unit_imu_live_capture PROPERTIES
    LABELS "unit;gui;live_source")

  # M8f: guided OpenCV Live Camera capture controller (real backend, tested
  # against a deterministic image-sequence built from the existing
  # aprilgrid_synthetic fixture PNGs; no physical camera required).
  if(MSCAL_WITH_OPENCV_CAMERA_BACKEND AND TARGET mscal_sources_live_opencv)
    add_executable(unit_camera_opencv_live_capture
                   test_camera_opencv_live_capture.cpp)
    target_link_libraries(unit_camera_opencv_live_capture PRIVATE
      mscal::gui::workbench
      mscal::options)
    target_include_directories(unit_camera_opencv_live_capture PRIVATE
      ${CMAKE_SOURCE_DIR}/gui)
    target_compile_features(unit_camera_opencv_live_capture PRIVATE cxx_std_20)
    target_compile_definitions(unit_camera_opencv_live_capture PRIVATE
      MSCAL_TEST_FIXTURE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../fixtures")
    add_test(NAME unit_camera_opencv_live_capture
             COMMAND unit_camera_opencv_live_capture)
    set_tests_properties(unit_camera_opencv_live_capture PROPERTIES
      LABELS "unit;gui;live_source;opencv_camera_backend")
  endif()

  # M8g: guided Serial Live IMU capture controller (real backend, tested
  # against a deterministic newline-delimited CSV fixture file written at
  # runtime; no real serial hardware required).
  if(MSCAL_WITH_SERIAL_IMU_BACKEND AND TARGET mscal_sources_live_serial_imu)
    add_executable(unit_imu_serial_live_capture
                   test_imu_serial_live_capture.cpp)
    target_link_libraries(unit_imu_serial_live_capture PRIVATE
      mscal::gui::workbench
      mscal::options)
    target_include_directories(unit_imu_serial_live_capture PRIVATE
      ${CMAKE_SOURCE_DIR}/gui)
    target_compile_features(unit_imu_serial_live_capture PRIVATE cxx_std_20)
    add_test(NAME unit_imu_serial_live_capture
             COMMAND unit_imu_serial_live_capture)
    set_tests_properties(unit_imu_serial_live_capture PROPERTIES
      LABELS "unit;gui;live_source;serial_imu_backend")
  endif()

  # M8h: guided Basler/pylon Live Camera capture controller (real backend,
  # tested against pylon's camera EMULATOR via PYLON_CAMEMU; no physical
  # camera required).
  if(MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND AND
     TARGET mscal_sources_live_basler_pylon)
    find_package(PylonSdk REQUIRED)
    add_executable(unit_camera_basler_pylon_live_capture
                   test_camera_basler_pylon_live_capture.cpp)
    target_link_libraries(unit_camera_basler_pylon_live_capture PRIVATE
      mscal::gui::workbench
      mscal::options)
    target_include_directories(unit_camera_basler_pylon_live_capture PRIVATE
      ${CMAKE_SOURCE_DIR}/gui)
    target_compile_features(unit_camera_basler_pylon_live_capture PRIVATE
      cxx_std_20)
    add_test(NAME unit_camera_basler_pylon_live_capture
             COMMAND unit_camera_basler_pylon_live_capture)
    set_tests_properties(unit_camera_basler_pylon_live_capture PROPERTIES
      LABELS "unit;gui;live_source;basler_pylon_camera_backend"
      ENVIRONMENT
        "PYLON_CAMEMU=2;LD_LIBRARY_PATH=${PylonSdk_LIBDIR};GENICAM_GENTL64_PATH=${PylonSdk_GENTL64_PATH}")
  endif()
endif()
