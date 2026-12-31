mscal_add_test(test_core SOURCES test_core.cpp LIBS mscal::core)
mscal_add_test(test_store SOURCES test_store.cpp LIBS mscal::store)
mscal_add_test(test_saved_records SOURCES test_saved_records.cpp LIBS mscal::store)
mscal_add_test(test_data SOURCES test_data.cpp LIBS mscal::data opencv_core opencv_imgcodecs)
mscal_add_test(test_stamp_gaps SOURCES test_stamp_gaps.cpp LIBS mscal::data)
mscal_add_test(test_pixel_format SOURCES test_pixel_format.cpp LIBS mscal::data opencv_core opencv_imgcodecs opencv_imgproc)
mscal_add_test(test_targets SOURCES test_targets.cpp LIBS mscal::targets opencv_calib3d opencv_imgcodecs)
mscal_add_test(test_checkerboard_search SOURCES test_checkerboard_search.cpp LIBS mscal::targets opencv_calib3d opencv_imgcodecs opencv_imgproc)
mscal_add_test(test_aprilgrid_corners SOURCES test_aprilgrid_corners.cpp
               LIBS mscal::engine mscal::targets apriltag::apriltag opencv_calib3d opencv_imgcodecs opencv_imgproc)
# Research: draws simulated recordings with the board of the test above. Built with the tests, not a test, never installed.
add_executable(mscal_draw_recipe ${PROJECT_SOURCE_DIR}/research/camera_imu/draw_recipe.cpp)
target_include_directories(mscal_draw_recipe PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(mscal_draw_recipe PRIVATE mscal::model apriltag::apriltag opencv_calib3d opencv_imgcodecs opencv_imgproc)
mscal_add_test(test_camera_intrinsics SOURCES test_camera_intrinsics.cpp
               LIBS mscal::algorithms mscal::targets mscal::data opencv_calib3d)
target_include_directories(test_camera_intrinsics PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)
mscal_add_test(test_board_shape SOURCES test_board_shape.cpp LIBS mscal::engine mscal::algorithms mscal::targets opencv_calib3d)
target_include_directories(test_board_shape PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)
mscal_add_test(test_trial_fit SOURCES test_trial_fit.cpp LIBS mscal::engine mscal::algorithms mscal::devices mscal::targets opencv_calib3d opencv_imgcodecs)
target_include_directories(test_trial_fit PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)
mscal_add_test(test_engine SOURCES test_engine.cpp LIBS mscal::engine opencv_calib3d opencv_imgcodecs)
mscal_add_test(test_capture SOURCES test_capture.cpp LIBS mscal::engine mscal::algorithms mscal::targets opencv_calib3d opencv_imgcodecs)
target_include_directories(test_capture PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)
# In this order: up to 276 s emulated beside heavy tests, and it gives up after 300 s (README.md, CI); a replay at real speed, one time timed
# by arrival; a disk that fills up by the clock; a recording that must run 200 ms after its start.
set(timing CollectTest.APictureTheRunDropsSupportsNothing LidarImuLive.TheRecordedStampsDoNotChangeTheVerdictOfAReplay
           CollectTest.TheDiskFillingUpIsSaidBeforeItStopsTheRecording CollectTest.FailuresSayWhatIsWrong)
list(JOIN timing ":" timing)
mscal_add_test(test_collect SOURCES test_collect.cpp LIBS mscal::engine mscal::devices mscal::targets opencv_calib3d opencv_imgcodecs
               TIMING ${timing})
mscal_add_test(test_two_square_sizes SOURCES test_two_square_sizes.cpp LIBS mscal::engine mscal::targets opencv_calib3d opencv_imgcodecs)
mscal_add_test(test_sensor_pose SOURCES test_sensor_pose.cpp LIBS mscal::engine)
mscal_add_test(test_loop_closure SOURCES test_loop_closure.cpp LIBS mscal::engine)
mscal_add_test(test_workflow SOURCES test_workflow.cpp LIBS mscal::engine opencv_calib3d opencv_imgcodecs)
mscal_add_test(test_evidence SOURCES test_evidence.cpp LIBS mscal::engine opencv_calib3d opencv_imgcodecs)
mscal_add_test(test_board_in_picture SOURCES test_board_in_picture.cpp LIBS mscal::engine mscal::devices apriltag::apriltag opencv_calib3d opencv_imgproc)
mscal_add_test(test_focal_twice SOURCES test_focal_twice.cpp LIBS mscal::engine)
mscal_add_test(test_guide_circle SOURCES test_guide_circle.cpp LIBS mscal::engine)
mscal_add_test(test_instruction SOURCES test_instruction.cpp LIBS mscal::engine)
mscal_add_test(test_imu_capture SOURCES test_imu_capture.cpp LIBS mscal::engine)
mscal_add_test(test_imu_noise_quality SOURCES test_imu_noise_quality.cpp LIBS mscal::engine)
if(MSCAL_WITH_PYLON)  # the refusal path only: no camera is enumerated or opened
  mscal_add_test(test_devices_pylon SOURCES test_devices_pylon.cpp LIBS mscal::devices)
  # The adapter with the SDK's emulated camera. Not a test of the suite and never installed: it runs by hand, in a container without
  # network and USB (tests/emulation/run.sh). It has the adapter's source in it, for its own way past the gate.
  find_package(pylon CONFIG REQUIRED HINTS /opt/pylon/share/pylon/cmake)
  add_executable(pylon_emulated ${PROJECT_SOURCE_DIR}/tests/emulation/pylon_emulated.cpp)
  target_link_libraries(pylon_emulated PRIVATE mscal::engine mscal::devices mscal::data pylon::pylon)
endif()
mscal_add_test(test_native_camera SOURCES test_native_camera.cpp LIBS mscal::engine mscal::devices mscal::data)
mscal_add_test(test_devices_ros2 SOURCES test_devices_ros2.cpp LIBS mscal::devices LABEL timing)
mscal_add_test(test_recording_endurance SOURCES test_recording_endurance.cpp LIBS mscal::engine mscal::devices mscal::data opencv_core opencv_imgcodecs
               LABEL timing)
mscal_add_test(test_devices SOURCES test_devices.cpp LIBS mscal::engine mscal::devices mscal::data opencv_core opencv_imgcodecs opencv_imgproc
               LABEL timing)
mscal_add_test(test_camera_imu_capture SOURCES test_camera_imu_capture.cpp LIBS mscal::engine opencv_calib3d opencv_imgcodecs)
mscal_add_test(test_camera_imu_area SOURCES test_camera_imu_area.cpp LIBS mscal::engine opencv_calib3d opencv_imgcodecs)
mscal_add_test(test_interchange SOURCES test_interchange.cpp LIBS mscal::engine opencv_calib3d opencv_imgcodecs)
mscal_add_test(test_consistency SOURCES test_consistency.cpp LIBS mscal::engine opencv_calib3d opencv_imgcodecs)
target_compile_definitions(test_consistency PRIVATE MSCAL_CLI="$<TARGET_FILE:mscal_cli>")
add_dependencies(test_consistency mscal_cli)
mscal_add_test(test_old_formats SOURCES test_old_formats.cpp LIBS mscal::engine mscal::devices mscal::data opencv_core)
# Writes a workspace with a made-up method. A program of its own, so that the tests that read it do not have the method.
add_executable(mscal_foreign_method_workspace foreign_method_workspace.cpp)
target_link_libraries(mscal_foreign_method_workspace PRIVATE mscal::engine)
target_compile_definitions(mscal_foreign_method_workspace PRIVATE MSCAL_SOURCE_DIR="${PROJECT_SOURCE_DIR}" MSCAL_FIXTURES_DIR="${PROJECT_SOURCE_DIR}/tests/fixtures")
mscal_add_test(test_unknown_method SOURCES test_unknown_method.cpp LIBS mscal::engine opencv_core)
target_compile_definitions(test_unknown_method PRIVATE MSCAL_CLI="$<TARGET_FILE:mscal_cli>" MSCAL_FIXTURES_DIR="${PROJECT_SOURCE_DIR}/tests/fixtures"
                           MSCAL_FOREIGN_WORKSPACE="$<TARGET_FILE:mscal_foreign_method_workspace>")
add_dependencies(test_unknown_method mscal_cli mscal_foreign_method_workspace)
if(MSCAL_BUILD_GUI)
  # Under ASan, full malloc stacks (slow unwinder) so the narrow Qt-offscreen suppressions in
  # tests/lsan.supp match: Qt is built without frame pointers. Appended to the preset's options.
  mscal_add_test(test_gui SOURCES test_gui.cpp LIBS mscal_gui_lib mscal::targets opencv_calib3d opencv_imgcodecs
                 ENVIRONMENT QT_QPA_PLATFORM=offscreen
                 ENVIRONMENT_MODIFICATION "ASAN_OPTIONS=string_append::fast_unwind_on_malloc=0")
  mscal_add_test(test_gui_flow SOURCES test_gui_flow.cpp LIBS mscal_gui_lib opencv_calib3d opencv_imgcodecs
                 ENVIRONMENT QT_QPA_PLATFORM=offscreen
                 ENVIRONMENT_MODIFICATION "ASAN_OPTIONS=string_append::fast_unwind_on_malloc=0")
  # These replay a recording at real speed; the first also kills the program that does.
  set(timing GuiSimple.AKilledCollectionIsOfferedAndCanBeUsed GuiSimple.ThePageTheReviewAndTheProgramAgree
             GuiSimple.TheProgramReplaysAndComputes)
  list(JOIN timing ":" timing)
  mscal_add_test(test_gui_simple SOURCES test_gui_simple.cpp LIBS mscal_gui_lib mscal::targets apriltag::apriltag opencv_calib3d opencv_imgcodecs opencv_imgproc
                 ENVIRONMENT QT_QPA_PLATFORM=offscreen
                 ENVIRONMENT_MODIFICATION "ASAN_OPTIONS=string_append::fast_unwind_on_malloc=0"
                 TIMING ${timing})
  target_compile_definitions(test_gui_simple PRIVATE MSCAL_CLI="$<TARGET_FILE:mscal_cli>")
  add_dependencies(test_gui_simple mscal_cli)
  mscal_add_test(test_gui_pose SOURCES test_gui_pose.cpp LIBS mscal_gui_lib
                 ENVIRONMENT QT_QPA_PLATFORM=offscreen
                 ENVIRONMENT_MODIFICATION "ASAN_OPTIONS=string_append::fast_unwind_on_malloc=0")
  target_compile_definitions(test_gui_pose PRIVATE MSCAL_CLI="$<TARGET_FILE:mscal_cli>")
  add_dependencies(test_gui_pose mscal_cli)
  mscal_add_test(test_gui_board SOURCES test_gui_board.cpp LIBS mscal_gui_lib mscal::targets apriltag::apriltag opencv_imgproc
                 ENVIRONMENT QT_QPA_PLATFORM=offscreen
                 ENVIRONMENT_MODIFICATION "ASAN_OPTIONS=string_append::fast_unwind_on_malloc=0")
  mscal_add_test(test_gui_focal SOURCES test_gui_focal.cpp LIBS mscal_gui_lib
                 ENVIRONMENT QT_QPA_PLATFORM=offscreen
                 ENVIRONMENT_MODIFICATION "ASAN_OPTIONS=string_append::fast_unwind_on_malloc=0")
  target_compile_definitions(test_gui_focal PRIVATE MSCAL_CLI="$<TARGET_FILE:mscal_cli>")
  add_dependencies(test_gui_focal mscal_cli)
  mscal_add_test(test_gui_loop SOURCES test_gui_loop.cpp LIBS mscal_gui_lib
                 ENVIRONMENT QT_QPA_PLATFORM=offscreen
                 ENVIRONMENT_MODIFICATION "ASAN_OPTIONS=string_append::fast_unwind_on_malloc=0")
  mscal_add_test(test_gui_look SOURCES test_gui_look.cpp LIBS mscal_gui_lib mscal::targets opencv_calib3d opencv_imgcodecs
                 ENVIRONMENT QT_QPA_PLATFORM=offscreen
                 ENVIRONMENT_MODIFICATION "ASAN_OPTIONS=string_append::fast_unwind_on_malloc=0")
  mscal_add_test(test_gui_unknown_method SOURCES test_gui_unknown_method.cpp LIBS mscal_gui_lib
                 ENVIRONMENT QT_QPA_PLATFORM=offscreen
                 ENVIRONMENT_MODIFICATION "ASAN_OPTIONS=string_append::fast_unwind_on_malloc=0")
  target_compile_definitions(test_gui_unknown_method PRIVATE MSCAL_FOREIGN_WORKSPACE="$<TARGET_FILE:mscal_foreign_method_workspace>"
                             MSCAL_FIXTURES_DIR="${PROJECT_SOURCE_DIR}/tests/fixtures")
  add_dependencies(test_gui_unknown_method mscal_foreign_method_workspace)
  mscal_add_test(test_gui_history SOURCES test_gui_history.cpp LIBS mscal_gui_lib
                 ENVIRONMENT QT_QPA_PLATFORM=offscreen
                 ENVIRONMENT_MODIFICATION "ASAN_OPTIONS=string_append::fast_unwind_on_malloc=0")
  target_compile_definitions(test_gui_history PRIVATE MSCAL_FIXTURES_DIR="${PROJECT_SOURCE_DIR}/tests/fixtures")
  # Real-dataset GUI flows: skipped unless MSCAL_GUI_DATASET_FLOWS=1 (minutes each).
  mscal_add_test(test_gui_datasets SOURCES test_gui_datasets.cpp LIBS mscal_gui_lib mscal::targets
                 ENVIRONMENT QT_QPA_PLATFORM=offscreen)
endif()
mscal_add_test(test_imu_noise SOURCES test_imu_noise.cpp LIBS mscal::algorithms)
target_include_directories(test_imu_noise PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)
mscal_add_test(test_camera_imu SOURCES test_camera_imu.cpp LIBS mscal::algorithms mscal::data opencv_calib3d)
target_include_directories(test_camera_imu PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)
mscal_add_test(test_camera_imu_refine SOURCES test_camera_imu_refine.cpp
               LIBS mscal::algorithms mscal::targets mscal::data opencv_calib3d)
mscal_add_test(test_gyro_attitude SOURCES test_gyro_attitude.cpp LIBS mscal::algorithms mscal::data mscal::targets opencv_calib3d)
target_include_directories(test_gyro_attitude PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)
target_include_directories(test_camera_imu_refine PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)
mscal_add_test(test_lidar_camera SOURCES test_lidar_camera.cpp LIBS mscal::algorithms opencv_calib3d)
target_include_directories(test_lidar_camera PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)
mscal_add_test(test_lidar_camera_e2e SOURCES test_lidar_camera_e2e.cpp LIBS mscal::engine opencv_calib3d opencv_imgcodecs)
mscal_add_test(test_lidar_imu SOURCES test_lidar_imu.cpp LIBS mscal::engine mscal::algorithms mscal::data opencv_calib3d)
target_include_directories(test_lidar_imu PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)
