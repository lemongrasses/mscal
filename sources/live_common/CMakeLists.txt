#-----------------------------------------------------------------------------
# sources/live_common — live-source contracts, lifecycle, timestamps,
# bounded delivery, and the source-manifest model (M8b).
#
# Depends on mscal_core only in its public API; yaml-cpp is confined to
# src/ (manifest parser), matching the adapters/common pattern. Threads are
# a public dependency because the source contracts are consumed across the
# acquisition-thread boundary.
#-----------------------------------------------------------------------------

find_package(Threads REQUIRED)

find_package(yaml-cpp CONFIG REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(MSCAL_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(MSCAL_YAML_CPP_TARGET yaml-cpp)
endif()

add_library(mscal_sources_live_common STATIC
  src/live_source_state.cpp
  src/live_timestamp.cpp
  src/live_source_manifest.cpp
)
add_library(mscal::sources::live_common ALIAS mscal_sources_live_common)

target_include_directories(mscal_sources_live_common
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_sources_live_common PUBLIC cxx_std_20)

target_link_libraries(mscal_sources_live_common
  PUBLIC  mscal::core
          Threads::Threads
  PRIVATE mscal::options
          ${MSCAL_YAML_CPP_TARGET}
)
