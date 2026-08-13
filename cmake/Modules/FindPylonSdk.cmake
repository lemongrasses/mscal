# FindPylonSdk.cmake — locate the Basler pylon Camera Software Suite via its
# vendored CMake package config (M8h).
#
# pylon is a PROPRIETARY, installer-only SDK (not vendorable through vcpkg),
# so it is discovered as a SYSTEM dependency here rather than as a vcpkg port.
# It honors $PYLON_ROOT / $PYLON_DEV_DIR (set by /opt/pylon/bin/
# pylon-setup-env.sh) and the default /opt/pylon install prefix. The vendor
# config (share/pylon/cmake/pylon-config.cmake) provides the imported target
# pylon::pylon.
#
# Sets:
#   PylonSdk_FOUND    - TRUE when the pylon package config was located
#   PylonSdk_VERSION  - the pylon version string
# and guarantees the imported target pylon::pylon is available.

# pylon's vendored config + the PYLON_ROOT env var trip the CMP0074 dev
# warning; opt into the modern behavior so configure output stays clean.
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

set(_pylon_hints "")
if(DEFINED ENV{PYLON_ROOT})
  list(APPEND _pylon_hints "$ENV{PYLON_ROOT}")
endif()
if(DEFINED ENV{PYLON_DEV_DIR})
  list(APPEND _pylon_hints "$ENV{PYLON_DEV_DIR}")
endif()
list(APPEND _pylon_hints "/opt/pylon")

find_package(pylon 12 CONFIG QUIET
  HINTS ${_pylon_hints}
  PATH_SUFFIXES share/pylon/cmake)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(PylonSdk
  REQUIRED_VARS pylon_DIR
  VERSION_VAR pylon_VERSION)

if(PylonSdk_FOUND)
  set(PylonSdk_VERSION "${pylon_VERSION}")
  # pylon_DIR is <root>/share/pylon/cmake; derive the install root and the
  # runtime paths tests need to load the shared libs + GenTL producers
  # (including the camera emulator, libpylon_TL_camemu.so).
  get_filename_component(PylonSdk_ROOT "${pylon_DIR}/../../.." ABSOLUTE)
  set(PylonSdk_LIBDIR "${PylonSdk_ROOT}/lib")
  set(PylonSdk_GENTL64_PATH "${PylonSdk_ROOT}/lib/gentlproducer/gtl")
endif()

unset(_pylon_hints)
