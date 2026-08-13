#-----------------------------------------------------------------------------
# tests/CMakeLists.txt — mscal test entry point.
#
# Wave 0a wired the static boundary check. Wave 0b adds the unit suite for
# the canonical Phase 1 types and the YAML I/O round-trip.
#-----------------------------------------------------------------------------

find_package(Python3 COMPONENTS Interpreter REQUIRED)

# Boundary check: --strict makes the test fail if zero headers were
# scanned (i.e. the include tree mysteriously disappeared). Wave 0b
# materializes the headers under core/include/mscal/, so this is now a
# real check, not just a "no banned includes among nothing" guard.
add_test(
  NAME core_include_boundary
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_SOURCE_DIR}/scripts/check_core_includes.py
    --root   ${CMAKE_SOURCE_DIR}
    --strict
)
set_tests_properties(core_include_boundary PROPERTIES
  LABELS "boundary;static-analysis"
)

if(TARGET mscal_cli)
  add_test(
    NAME mscal_cli_version
    COMMAND mscal_cli --version
  )
  set_tests_properties(mscal_cli_version PROPERTIES
    LABELS "smoke;cli"
    PASS_REGULAR_EXPRESSION "[0-9]+\\.[0-9]+\\.[0-9]+"
  )
endif()

# Unit tests use a tiny in-tree check macro (tests/unit/check_macros.hpp)
# rather than GoogleTest. See ADR-0002 / Wave 0b report.
if(NOT BUILD_TESTING)
  return()
endif()

add_subdirectory(unit)

# E2E tests are CTest-driven Python scripts that exec the built CLI
# binary against fixtures under tests/fixtures/.
if(TARGET mscal_cli)
  add_test(
    NAME e2e_inspect_dataset_imu
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_inspect_dataset_imu.py
      $<TARGET_FILE:mscal_cli>
      ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/imu/simple_static_imu.csv
  )
  set_tests_properties(e2e_inspect_dataset_imu PROPERTIES
    LABELS "e2e;cli;imu"
  )

  add_test(
    NAME e2e_inspect_dataset_imu_formats
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_inspect_dataset_imu_formats.py
      $<TARGET_FILE:mscal_cli>
      ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/imu/simple_static_imu.csv
  )
  set_tests_properties(e2e_inspect_dataset_imu_formats PROPERTIES
    LABELS "e2e;cli;imu;adapter"
  )

  add_test(
    NAME e2e_inspect_dataset_euroc_imu
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_inspect_dataset_euroc_imu.py
      $<TARGET_FILE:mscal_cli>
  )
  set_tests_properties(e2e_inspect_dataset_euroc_imu PROPERTIES
    LABELS "e2e;cli;imu;adapter"
  )

  # M2a: end-to-end Allan-variance debug subcommand. Uses the M1
  # fixture; ten samples is enough to populate every output artifact
  # even though it is too short for meaningful noise fitting.
  add_test(
    NAME e2e_imu_allan_debug
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_imu_allan_debug.py
      $<TARGET_FILE:mscal_cli>
      ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/imu/simple_static_imu.csv
  )
  set_tests_properties(e2e_imu_allan_debug PROPERTIES
    LABELS "e2e;cli;imu;allan"
  )

  # M2a: MATLAB parity harness. Skips with exit 0 when the golden
  # fixture files are absent (see tests/fixtures/imu_allan/README.md).
  add_test(
    NAME e2e_imu_allan_matlab_parity
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_imu_allan_matlab_parity.py
      $<TARGET_FILE:mscal_cli>
      ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/imu_allan
  )
  set_tests_properties(e2e_imu_allan_matlab_parity PROPERTIES
    LABELS "e2e;cli;imu;allan;parity"
  )

  add_test(
    NAME e2e_detect_targets_debug
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_detect_targets_debug.py
      $<TARGET_FILE:mscal_cli>
      ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/images/aprilgrid_synthetic
  )
  set_tests_properties(e2e_detect_targets_debug PROPERTIES
    LABELS "e2e;cli;camera;target_detection"
  )

  add_test(
    NAME e2e_inspect_dataset_images
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_inspect_dataset_images.py
      $<TARGET_FILE:mscal_cli>
      ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/imu/simple_static_imu.csv
  )
  set_tests_properties(e2e_inspect_dataset_images PROPERTIES
    LABELS "e2e;cli;camera"
  )

  add_test(
    NAME e2e_inspect_dataset_euroc_camera
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_inspect_dataset_euroc_camera.py
      $<TARGET_FILE:mscal_cli>
  )
  set_tests_properties(e2e_inspect_dataset_euroc_camera PROPERTIES
    LABELS "e2e;cli;camera"
  )

  add_test(
    NAME e2e_imu_calibrate
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_imu_calibrate.py
      $<TARGET_FILE:mscal_cli>
      ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/imu_allan/matlab_reference_input.csv
  )
  set_tests_properties(e2e_imu_calibrate PROPERTIES
    LABELS "e2e;cli;imu;calibrate"
  )

  add_test(
    NAME e2e_camera_calibrate
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_camera_calibrate.py
      $<TARGET_FILE:mscal_cli>
  )
  set_tests_properties(e2e_camera_calibrate PROPERTIES
    LABELS "e2e;cli;camera;calibrate"
  )

  add_test(
    NAME e2e_select_target_observations
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_select_target_observations.py
      $<TARGET_FILE:mscal_cli>
  )
  set_tests_properties(e2e_select_target_observations PROPERTIES
    LABELS "e2e;cli;camera;calibrate"
  )

  add_test(
    NAME e2e_run_camera_checkerboard_smoke
    COMMAND
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_run_camera_checkerboard_smoke.py
  )
  set_tests_properties(e2e_run_camera_checkerboard_smoke PROPERTIES
    LABELS "e2e;camera;manual_validation"
  )
endif()

# M5a: static artifact viewer skeleton (no CLI binary required).
add_test(
  NAME e2e_mscal_viewer_skeleton
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_mscal_viewer_skeleton.py
)
set_tests_properties(e2e_mscal_viewer_skeleton PROPERTIES
  LABELS "e2e;gui"
)

# M5aj: EuRoC adapter design doc presence.
add_test(
  NAME e2e_euroc_adapter_design
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_euroc_adapter_design.py
)
set_tests_properties(e2e_euroc_adapter_design PROPERTIES
  LABELS "e2e;manual_validation"
)

# M5ap: target observation view selection design doc presence.
add_test(
  NAME e2e_target_observation_view_selection_design
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_target_observation_view_selection_design.py
)
set_tests_properties(e2e_target_observation_view_selection_design PROPERTIES
  LABELS "e2e;manual_validation"
)

# M5ar: AprilGrid detector design doc presence.
add_test(
  NAME e2e_aprilgrid_detector_design
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_aprilgrid_detector_design.py
)
set_tests_properties(e2e_aprilgrid_detector_design PROPERTIES
  LABELS "e2e;manual_validation"
)

# M6b3: target-config Phase 1 signoff doc presence.
add_test(
  NAME e2e_target_config_phase1_signoff
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_target_config_phase1_signoff.py
)
set_tests_properties(e2e_target_config_phase1_signoff PROPERTIES
  LABELS "e2e;manual_validation"
)

# M5f: native GUI workbench skeleton (sources/docs only; no window).
add_test(
  NAME e2e_native_gui_skeleton
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_skeleton.py
)
set_tests_properties(e2e_native_gui_skeleton PROPERTIES
  LABELS "e2e;gui"
)

# M6d1: native GUI target observation review doc presence.
add_test(
  NAME e2e_native_gui_target_observation_review
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_target_observation_review.py
)
set_tests_properties(e2e_native_gui_target_observation_review PROPERTIES
  LABELS "e2e;gui;manual_validation"
)

# M6d2: AprilGrid overlay label formula and source/doc checks.
add_test(
  NAME e2e_native_gui_aprilgrid_overlay_label
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_aprilgrid_overlay_label.py
)
set_tests_properties(e2e_native_gui_aprilgrid_overlay_label PROPERTIES
  LABELS "e2e;gui"
)

# M6d3: Quality summary / gate_results widgets source/doc checks.
add_test(
  NAME e2e_native_gui_quality_summary_widgets
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_quality_summary_widgets.py
)
set_tests_properties(e2e_native_gui_quality_summary_widgets PROPERTIES
  LABELS "e2e;gui"
)

# M7a: Camera quality diagnostics source/doc checks.
add_test(
  NAME e2e_native_gui_camera_quality_diagnostics
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_camera_quality_diagnostics.py
)
set_tests_properties(e2e_native_gui_camera_quality_diagnostics PROPERTIES
  LABELS "e2e;gui"
)

# M7b: Camera dataset preflight source/doc checks.
add_test(
  NAME e2e_native_gui_camera_dataset_preflight
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_camera_dataset_preflight.py
)
set_tests_properties(e2e_native_gui_camera_dataset_preflight PROPERTIES
  LABELS "e2e;gui"
)

# M6e2: EuRoC camera-config real smoke doc presence.
add_test(
  NAME e2e_camera_config_real_smoke_doc
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_camera_config_real_smoke_doc.py
)
set_tests_properties(e2e_camera_config_real_smoke_doc PROPERTIES
  LABELS "e2e;manual_validation"
)

# M6f1: Phase 1 camera calibration consolidation doc presence.
add_test(
  NAME e2e_camera_calibration_phase1_consolidation
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_camera_calibration_phase1_consolidation.py
)
set_tests_properties(e2e_camera_calibration_phase1_consolidation PROPERTIES
  LABELS "e2e;manual_validation"
)

# M6env1: developer environment baseline doc/script presence.
add_test(
  NAME e2e_developer_environment_baseline
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_developer_environment_baseline.py
)
set_tests_properties(e2e_developer_environment_baseline PROPERTIES
  LABELS "e2e;manual_validation"
)

# M6d4: camera example artifact bundle completeness and portability.
add_test(
  NAME e2e_camera_example_artifacts
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_camera_example_artifacts.py
)
set_tests_properties(e2e_camera_example_artifacts PROPERTIES
  LABELS "e2e;manual_validation"
)

# M6f2: Phase 1 camera calibration release note doc presence.
add_test(
  NAME e2e_camera_calibration_phase1_release_note
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_camera_calibration_phase1_release_note.py
)
set_tests_properties(e2e_camera_calibration_phase1_release_note PROPERTIES
  LABELS "e2e;manual_validation"
)

add_test(
  NAME e2e_native_gui_euroc_demo_baseline
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_euroc_demo_baseline.py
)
set_tests_properties(e2e_native_gui_euroc_demo_baseline PROPERTIES
  LABELS "e2e;manual_validation"
)

# M6g2: native GUI --smoke-exit and --open-artifacts headless smoke.
add_test(
  NAME e2e_native_gui_xvfb_smoke
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_xvfb_smoke.py
)
set_tests_properties(e2e_native_gui_xvfb_smoke PROPERTIES
  LABELS "e2e;gui"
)

# M6h0: native GUI calibration workflow architecture doc presence.
add_test(
  NAME e2e_native_gui_calibration_workflow_design
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_calibration_workflow_design.py
)
set_tests_properties(e2e_native_gui_calibration_workflow_design PROPERTIES
  LABELS "e2e;gui"
)

# M6h1: native GUI session shell source/docs/smoke presence.
add_test(
  NAME e2e_native_gui_session_shell
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_session_shell.py
)
set_tests_properties(e2e_native_gui_session_shell PROPERTIES
  LABELS "e2e;gui"
)

# M6h2: native GUI camera data source selector and image preview.
add_test(
  NAME e2e_native_gui_camera_data_source_preview
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_camera_data_source_preview.py
)
set_tests_properties(e2e_native_gui_camera_data_source_preview PROPERTIES
  LABELS "e2e;gui"
)

# M6h3: native GUI camera target observation preview and overlay.
add_test(
  NAME e2e_native_gui_camera_target_observation_preview
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_camera_target_observation_preview.py
)
set_tests_properties(e2e_native_gui_camera_target_observation_preview PROPERTIES
  LABELS "e2e;gui"
)

# M6h4: native GUI camera coverage guidance prototype.
add_test(
  NAME e2e_native_gui_camera_coverage_guidance
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_camera_coverage_guidance.py
)
set_tests_properties(e2e_native_gui_camera_coverage_guidance PROPERTIES
  LABELS "e2e;gui"
)

# M6h4a: native GUI camera detector execution hook.
add_test(
  NAME e2e_native_gui_detector_execution_hook
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_detector_execution_hook.py
)
set_tests_properties(e2e_native_gui_detector_execution_hook PROPERTIES
  LABELS "e2e;gui"
)

# M6h4b: native GUI camera config picker workflow polish.
add_test(
  NAME e2e_native_gui_camera_config_picker
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_camera_config_picker.py
)
set_tests_properties(e2e_native_gui_camera_config_picker PROPERTIES
  LABELS "e2e;gui"
)

# M6h5: native GUI camera calibration run integration.
add_test(
  NAME e2e_native_gui_camera_calibration_run
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_camera_calibration_run.py
)
set_tests_properties(e2e_native_gui_camera_calibration_run PROPERTIES
  LABELS "e2e;gui"
)

add_test(
  NAME e2e_native_gui_camera_workflow_demo_pass
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_camera_workflow_demo_pass.py
)
set_tests_properties(e2e_native_gui_camera_workflow_demo_pass PROPERTIES
  LABELS "e2e;gui"
)

add_test(
  NAME e2e_imu_artifact_contract
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_imu_artifact_contract.py
)
set_tests_properties(e2e_imu_artifact_contract PROPERTIES
  LABELS "e2e;imu"
)

add_test(
  NAME e2e_imu_artifact_bundle_normalization
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_imu_artifact_bundle_normalization.py
)
set_tests_properties(e2e_imu_artifact_bundle_normalization PROPERTIES
  LABELS "e2e;imu;artifacts"
  TIMEOUT 300
)

add_test(
  NAME e2e_native_gui_imu_raw_preview
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_imu_raw_preview.py
)
set_tests_properties(e2e_native_gui_imu_raw_preview PROPERTIES
  LABELS "e2e;gui;imu"
)

add_test(
  NAME e2e_native_gui_imu_allan_curve_preview
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_imu_allan_curve_preview.py
)
set_tests_properties(e2e_native_gui_imu_allan_curve_preview PROPERTIES
  LABELS "e2e;gui;imu;allan"
)

add_test(
  NAME e2e_native_gui_imu_calibration_execution
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_imu_calibration_execution.py
)
set_tests_properties(e2e_native_gui_imu_calibration_execution PROPERTIES
  LABELS "e2e;gui;imu;calibration"
  TIMEOUT 300
)

add_test(
  NAME e2e_native_gui_unified_camera_imu_demo
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_unified_camera_imu_demo.py
)
set_tests_properties(e2e_native_gui_unified_camera_imu_demo PROPERTIES
  LABELS "e2e;gui;imu;camera;unified"
  TIMEOUT 300
)

# M6j2: Phase 1 Camera + IMU GUI demo guide doc presence.
add_test(
  NAME e2e_phase1_camera_imu_demo_guide
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_phase1_camera_imu_demo_guide.py
)
set_tests_properties(e2e_phase1_camera_imu_demo_guide PROPERTIES
  LABELS "e2e;manual_validation;gui"
)

add_test(
  NAME e2e_native_gui_fixed_layout_shell
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_fixed_layout_shell.py
)
set_tests_properties(e2e_native_gui_fixed_layout_shell PROPERTIES
  LABELS "e2e;gui;layout"
  TIMEOUT 300
)

add_test(
  NAME e2e_native_gui_fixed_layout_tab_switch
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_fixed_layout_tab_switch.py
)
set_tests_properties(e2e_native_gui_fixed_layout_tab_switch PROPERTIES
  LABELS "e2e;gui;layout"
  TIMEOUT 300
)

# M6j5: mockup-driven GUI layout redesign (sidebar navigation + card pages).
add_test(
  NAME e2e_native_gui_mockup_layout_redesign
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_mockup_layout_redesign.py
)
set_tests_properties(e2e_native_gui_mockup_layout_redesign PROPERTIES
  LABELS "e2e;gui;layout"
  TIMEOUT 300
)

# M6j6: native path picker and path safety UX (NFD-Extended dialogs,
# draw_path_picker_row, expand_user_path / normalize_user_path).
add_test(
  NAME e2e_native_gui_path_picker_ux
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_path_picker_ux.py
)
set_tests_properties(e2e_native_gui_path_picker_ux PROPERTIES
  LABELS "e2e;gui;path"
  TIMEOUT 300
)

# M6j7: global visual polish pass (shared badges/buttons, glyph policy,
# sidebar feedback, narrow-viewport fallback, menu cleanup).
add_test(
  NAME e2e_native_gui_visual_polish
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_visual_polish.py
)
set_tests_properties(e2e_native_gui_visual_polish PROPERTIES
  LABELS "e2e;gui;visual_polish"
  TIMEOUT 300
)

# M6j10: IMU accelerometer raw-preview scale mode (shared / per-axis toggle,
# visualization-only, gravity never removed).
add_test(
  NAME e2e_native_gui_imu_accel_preview_scaling
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_imu_accel_preview_scaling.py
)
set_tests_properties(e2e_native_gui_imu_accel_preview_scaling PROPERTIES
  LABELS "e2e;gui;imu"
  TIMEOUT 300
)

# M8e: guided Live Camera/IMU capture integration (deterministic fakes).
add_test(
  NAME e2e_native_gui_live_capture_integration
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_live_capture_integration.py
)
set_tests_properties(e2e_native_gui_live_capture_integration PROPERTIES
  LABELS "e2e;gui;live_source"
  TIMEOUT 300
)

# M8f: OpenCV VideoCapture live Camera backend, GUI integration.
add_test(
  NAME e2e_native_gui_opencv_camera_backend
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_opencv_camera_backend.py
)
set_tests_properties(e2e_native_gui_opencv_camera_backend PROPERTIES
  LABELS "e2e;gui;live_source;opencv_camera_backend"
  TIMEOUT 300
)

# M8g: Serial (UART) live IMU backend, GUI integration.
add_test(
  NAME e2e_native_gui_serial_imu_backend
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_serial_imu_backend.py
)
set_tests_properties(e2e_native_gui_serial_imu_backend PROPERTIES
  LABELS "e2e;gui;live_source;serial_imu_backend"
  TIMEOUT 300
)

# M8h: Basler pylon live Camera backend, GUI integration (pylon camera
# emulator; skips gracefully when the backend is not built or Xvfb/pylon is
# unavailable).
add_test(
  NAME e2e_native_gui_basler_pylon_camera_backend
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_native_gui_basler_pylon_camera_backend.py
)
set_tests_properties(e2e_native_gui_basler_pylon_camera_backend PROPERTIES
  LABELS "e2e;gui;live_source;basler_pylon_camera_backend"
  TIMEOUT 300
)

# Agent workflow contract v2: one canonical protocol with thin wrappers.
add_test(
  NAME e2e_agent_workflow_contract
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/e2e/e2e_agent_workflow_contract.py
)
set_tests_properties(e2e_agent_workflow_contract PROPERTIES
  LABELS "e2e;agent;workflow"
)
