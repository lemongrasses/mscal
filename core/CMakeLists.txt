#-----------------------------------------------------------------------------
# core/CMakeLists.txt — mscal_core placeholder (Wave 0a).
#
# At Wave 0a, mscal_core is intentionally empty. It exists only to:
#   - prove the build graph compiles a real C++20 TU,
#   - own the public include directory layout (include/mscal/),
#   - export mscal::capabilities so downstream targets get capabilities.hpp.
#
# Wave 0b will populate this target with the canonical types listed in
# docs/adr/0001_phase1_architecture.md.
#-----------------------------------------------------------------------------

add_library(mscal_core STATIC src/placeholder.cpp)
add_library(mscal::core ALIAS mscal_core)

target_include_directories(mscal_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_core PUBLIC cxx_std_20)

target_link_libraries(mscal_core
  PUBLIC
    mscal::capabilities
  PRIVATE
    mscal::options
)
