include(GoogleTest)

# mscal_add_test(<name> SOURCES <files...> LIBS <targets...> [LABEL <label>] [TIMING <Suite.Test>[:<Suite.Test>...]])
# Label "timing": the test depends on real time (a source at its own rate, a killed process, a deadline).
# scripts/ci_tests.sh runs those in a pass of their own, after the heavy tests. TIMING: only these tests of the program.
function(mscal_add_test name)
  cmake_parse_arguments(T "" "LABEL;TIMING" "SOURCES;LIBS;ENVIRONMENT;ENVIRONMENT_MODIFICATION" ${ARGN})
  add_executable(${name} ${T_SOURCES})
  target_link_libraries(${name} PRIVATE ${T_LIBS} GTest::gtest_main)
  target_compile_definitions(${name} PRIVATE
    MSCAL_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
    MSCAL_FIXTURES_DIR="${PROJECT_SOURCE_DIR}/tests/fixtures")
  set(props)
  if(T_LABEL)
    list(APPEND props LABELS "${T_LABEL}")
  endif()
  if(T_ENVIRONMENT)
    list(APPEND props ENVIRONMENT "${T_ENVIRONMENT}")
  endif()
  if(T_ENVIRONMENT_MODIFICATION)
    list(APPEND props ENVIRONMENT_MODIFICATION "${T_ENVIRONMENT_MODIFICATION}")
  endif()
  if(props)
    list(PREPEND props PROPERTIES)
  endif()
  if(T_TIMING)
    gtest_discover_tests(${name} DISCOVERY_TIMEOUT 60 TEST_FILTER "-${T_TIMING}" ${props})
    if(NOT props)
      set(props PROPERTIES)
    endif()
    gtest_discover_tests(${name} DISCOVERY_TIMEOUT 60 TEST_LIST ${name}_TIMING_TESTS TEST_FILTER "${T_TIMING}" ${props} LABELS timing)
  else()
    gtest_discover_tests(${name} DISCOVERY_TIMEOUT 60 ${props})
  endif()
endfunction()

add_subdirectory(unit)

# CLI end-to-end tests drive the real `mscal` binary (Python 3 + OpenCV for the synthetic set).
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
  foreach(t cli_synthetic cli_imu convert_rosbag1 convert_rosbag2 convert_rosbag2_lidar convert_osf convert_packets rig_system record_recover device_system raw_bayer rosbag_params tampered_records
            native_camera)
    add_test(NAME e2e_${t}
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/e2e/test_${t}.py $<TARGET_FILE:mscal_cli>)
    set_tests_properties(e2e_${t} PROPERTIES SKIP_RETURN_CODE 77 LABELS e2e TIMEOUT 900)
  endforeach()
  add_test(NAME e2e_bench_recording
           COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/e2e/test_bench_recording.py $<TARGET_FILE:mscal_bench_recording>)
  set_tests_properties(e2e_bench_recording PROPERTIES LABELS "e2e;timing" TIMEOUT 900)
  set_tests_properties(e2e_record_recover e2e_device_system PROPERTIES LABELS "e2e;timing")
  # One entry for each part of test_cli_datasets.py (PARTS there), so that they run side by side.
  foreach(p euroc tum own tum_imu euroc_camera_imu tum1024_camera_imu kitti_lidar_camera)
    add_test(NAME e2e_cli_datasets_${p}
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/e2e/test_cli_datasets.py $<TARGET_FILE:mscal_cli> ${p})
    set_tests_properties(e2e_cli_datasets_${p} PROPERTIES SKIP_RETURN_CODE 77 LABELS "e2e;dataset" TIMEOUT 900)
  endforeach()
  set(installed $<TARGET_FILE:mscal_cli> $<TARGET_FILE:mscal_bench_recording>)
  if(TARGET mscal_gui)
    list(APPEND installed $<TARGET_FILE:mscal_gui>)
  endif()
  add_test(NAME e2e_version_line
           COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/e2e/test_version_line.py ${CMAKE_COMMAND}
                   ${PROJECT_SOURCE_DIR}/cmake/BuildCommit.cmake ${installed})
  set_tests_properties(e2e_version_line PROPERTIES LABELS e2e TIMEOUT 900)
  add_test(NAME image_reads COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/image_reads.py ${PROJECT_SOURCE_DIR})
  add_test(NAME configure_again COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/configure_again.py ${PROJECT_SOURCE_DIR})
  add_test(NAME number_parsing COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/number_parsing.py ${PROJECT_SOURCE_DIR})
endif()
