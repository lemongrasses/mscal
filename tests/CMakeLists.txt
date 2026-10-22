include(GoogleTest)

# mscal_add_test(<name> SOURCES <files...> LIBS <targets...>)
function(mscal_add_test name)
  cmake_parse_arguments(T "" "" "SOURCES;LIBS" ${ARGN})
  add_executable(${name} ${T_SOURCES})
  target_link_libraries(${name} PRIVATE ${T_LIBS} GTest::gtest_main)
  target_compile_definitions(${name} PRIVATE
    MSCAL_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
    MSCAL_FIXTURES_DIR="${PROJECT_SOURCE_DIR}/tests/fixtures")
  gtest_discover_tests(${name} DISCOVERY_TIMEOUT 60)
endfunction()

add_subdirectory(unit)
