#-----------------------------------------------------------------------------
# sources/live_basler_pylon — Basler pylon production live Camera backend
# (M8h).
#
# The industrial single-Camera backend implementing the M8b ILiveCameraSource
# contract on top of the Basler pylon SDK (Pylon::CInstantCamera grab loop).
# Validates end to end against pylon's camera EMULATOR transport
# (PYLON_CAMEMU) so automated tests need no physical hardware.
#
# pylon is a PROPRIETARY, installer-only SDK discovered as a SYSTEM dependency
# (see cmake/Modules/FindPylonSdk.cmake); it is NOT vendorable through vcpkg.
# The public header is PIMPL and leaks no pylon types, matching
# backends/opencv_intrinsics and sources/live_opencv. Gated by
# MSCAL_WITH_BASLER_PYLON_CAMERA_BACKEND (default OFF, auto-disabled when the
# SDK is absent); the surrounding sources/CMakeLists.txt only adds this
# subdirectory when the flag survived discovery in cmake/Capabilities.cmake.
#-----------------------------------------------------------------------------

# Capabilities.cmake already resolved the pylon SDK (find_package(PylonSdk));
# re-find here so the imported target pylon::pylon is in scope for linking.
find_package(PylonSdk REQUIRED)

add_library(mscal_sources_live_basler_pylon STATIC
  src/pylon_live_camera_source.cpp
)
add_library(mscal::sources::live_basler_pylon ALIAS
  mscal_sources_live_basler_pylon)

target_include_directories(mscal_sources_live_basler_pylon
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_sources_live_basler_pylon PUBLIC cxx_std_20)

target_link_libraries(mscal_sources_live_basler_pylon
  PUBLIC  mscal::sources::live_common
  PRIVATE mscal::options
          pylon::pylon
)
