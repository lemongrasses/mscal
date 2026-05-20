#-----------------------------------------------------------------------------
# apps/mscal_cli/CMakeLists.txt — mscal-cli executable.
#
# Wave 0a: minimal CLI11-based entry point that registers all three Phase 1
# subcommands and returns exit code 5 (internal/not-implemented). Real
# pipelines arrive in M2 / M4 / M5+.
#-----------------------------------------------------------------------------

find_package(CLI11 CONFIG REQUIRED)

add_executable(mscal_cli main.cpp)
set_target_properties(mscal_cli PROPERTIES
  OUTPUT_NAME "mscal-cli"
)

target_link_libraries(mscal_cli
  PRIVATE
    mscal::core
    mscal::adapters::imu_csv
    mscal::capabilities
    mscal::options
    CLI11::CLI11
)
