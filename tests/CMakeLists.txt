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
