include(GoogleTest)

# mscal_add_test(<name> SOURCES <files...> LIBS <targets...>)
function(mscal_add_test name)
  cmake_parse_arguments(T "" "" "SOURCES;LIBS;ENVIRONMENT" ${ARGN})
  add_executable(${name} ${T_SOURCES})
  target_link_libraries(${name} PRIVATE ${T_LIBS} GTest::gtest_main)
  target_compile_definitions(${name} PRIVATE
    MSCAL_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
    MSCAL_FIXTURES_DIR="${PROJECT_SOURCE_DIR}/tests/fixtures")
  if(T_ENVIRONMENT)
    gtest_discover_tests(${name} DISCOVERY_TIMEOUT 60 PROPERTIES ENVIRONMENT "${T_ENVIRONMENT}")
  else()
    gtest_discover_tests(${name} DISCOVERY_TIMEOUT 60)
  endif()
endfunction()

add_subdirectory(unit)

# CLI end-to-end tests drive the real `mscal` binary (Python 3 + OpenCV for the synthetic set).
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
  foreach(t cli_synthetic cli_imu cli_datasets)
    add_test(NAME e2e_${t}
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/e2e/test_${t}.py $<TARGET_FILE:mscal_cli>)
    set_tests_properties(e2e_${t} PROPERTIES SKIP_RETURN_CODE 77 LABELS e2e TIMEOUT 900)
  endforeach()
  set_tests_properties(e2e_cli_datasets PROPERTIES LABELS "e2e;dataset")
endif()
