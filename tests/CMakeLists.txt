#-----------------------------------------------------------------------------
# tests/CMakeLists.txt — mscal test entry point (Wave 0a).
#
# Wave 0a only wires the public-header boundary check as a ctest test. Unit
# / integration / e2e suites get their own subdirectories as they arrive.
#-----------------------------------------------------------------------------

find_package(Python3 COMPONENTS Interpreter REQUIRED)

add_test(
  NAME core_include_boundary
  COMMAND
    ${Python3_EXECUTABLE}
    ${CMAKE_SOURCE_DIR}/scripts/check_core_includes.py
    --root ${CMAKE_SOURCE_DIR}
)
set_tests_properties(core_include_boundary PROPERTIES
  LABELS "boundary;static-analysis"
)

# CLI smoke test: mscal-cli --version exits 0 and prints the version macro.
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

# Wave 0b will add tests/unit/, tests/integration/, tests/e2e/.
