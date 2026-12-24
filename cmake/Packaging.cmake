# Install rules and the Debian package (docs/deployment.md). Only the component "runtime" is installed
# and packaged: the fetched dependencies (apriltag, Ceres, ...) are linked statically and their own install
# rules (component "Unspecified") are left out. Hardware adapters are whatever the build enabled
# (MSCAL_WITH_PYLON, MSCAL_WITH_ROS2; default OFF); the package never contains the hardware policy (docs/devices.md).
include(GNUInstallDirs)

install(TARGETS mscal_cli mscal_bench_recording RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT runtime)
if(TARGET mscal_gui)
  install(TARGETS mscal_gui RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} COMPONENT runtime)
  install(FILES packaging/mscal.desktop DESTINATION ${CMAKE_INSTALL_DATADIR}/applications COMPONENT runtime)
endif()
# Offline converters for rig recordings (python3; rosbags as documented in docs/guide/rig-recording.md).
install(FILES scripts/convert/bag2_reader.py scripts/convert/lidar_writer.py scripts/convert/osf_reader.py  # parts of rosbag2_camera_imu.py
        DESTINATION ${CMAKE_INSTALL_DATADIR}/mscal/convert COMPONENT runtime)
install(PROGRAMS scripts/convert/rosbag2_camera_imu.py scripts/convert/rosbag2_survey.py scripts/convert/rosbag1_lidar_imu.py
                 scripts/convert/rosbag_params.py
        DESTINATION ${CMAKE_INSTALL_DATADIR}/mscal/convert COMPONENT runtime)
if(MSCAL_WITH_ROS2)
  install(PROGRAMS scripts/ros2/mscal_ros2_stream.py DESTINATION ${CMAKE_INSTALL_DATADIR}/mscal/ros2 COMPONENT runtime)
endif()
install(FILES README.md LICENSE DESTINATION ${CMAKE_INSTALL_DOCDIR} COMPONENT runtime)
install(DIRECTORY docs/guide DESTINATION ${CMAKE_INSTALL_DOCDIR} COMPONENT runtime)
install(FILES docs/deployment.md docs/devices.md docs/timing.md docs/interchange.md docs/known-issues.md
              docs/release-candidate.md docs/release-notes.md
        DESTINATION ${CMAKE_INSTALL_DOCDIR} COMPONENT runtime)

set(CPACK_PACKAGE_NAME mscal)
set(CPACK_PACKAGE_VENDOR "mscal")
set(CPACK_PACKAGE_VERSION ${MSCAL_VERSION})  # and the commit, added when packing:
set(CPACK_PROJECT_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/cmake/PackageVersion.cmake)
set(CPACK_MSCAL_PACKAGE_COMMIT ${CMAKE_BINARY_DIR}/apps/build_info/package_commit.txt)
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "${PROJECT_DESCRIPTION}")
set(CPACK_PACKAGE_INSTALL_DIRECTORY mscal)
set(CPACK_RESOURCE_FILE_LICENSE ${CMAKE_CURRENT_SOURCE_DIR}/LICENSE)
set(CPACK_GENERATOR DEB)
set(CPACK_COMPONENTS_ALL runtime)
set(CPACK_DEB_COMPONENT_INSTALL ON)
set(CPACK_COMPONENTS_GROUPING ALL_COMPONENTS_IN_ONE)
set(CPACK_DEBIAN_FILE_NAME DEB-DEFAULT)
set(CPACK_DEBIAN_PACKAGE_MAINTAINER "mscal maintainers")
set(CPACK_DEBIAN_PACKAGE_SECTION science)
# The target architecture (also when cross-compiling: dpkg on the build machine would name its own).
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE arm64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
  set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE amd64)
endif()
# Library dependencies from the binaries (dpkg-shlibdeps): on the Jetson-like image they name NVIDIA's
# OpenCV package, on Ubuntu Ubuntu's. Build the package where it will be installed (or in its image).
option(MSCAL_DEB_SHLIBDEPS "Compute the package's library dependencies with dpkg-shlibdeps" ON)
set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ${MSCAL_DEB_SHLIBDEPS})
# Dependencies dpkg-shlibdeps cannot find: NVIDIA's `libopencv` package (Jetson) ships no shlibs file, so its
# libraries map to no package and OpenCV would be missing from Depends. scripts/package_check.sh sets
# "libopencv (>= 4.8.0)"; an Ubuntu build needs nothing here.
set(MSCAL_DEB_EXTRA_DEPENDS "" CACHE STRING "Extra Depends of the Debian package (comma-separated)")
set(CPACK_DEBIAN_PACKAGE_DEPENDS "${MSCAL_DEB_EXTRA_DEPENDS}")
set(CPACK_DEBIAN_PACKAGE_SUGGESTS "python3, python3-numpy, python3-opencv")
include(CPack)
