#-----------------------------------------------------------------------------
# sources/live_recording — live-source recording pipelines (M8c camera,
# M8d IMU).
#
# Consumes the live_common recording delivery path on a dedicated writer
# thread and materializes finite datasets readable by the EXISTING
# adapters (image_folder sidecar CSV; canonical IMU CSV in M8d). No
# hardware backends, no detector/calibration logic, no GUI.
#
# OpenCV imgcodecs is the repository's existing image-writing dependency;
# it stays PRIVATE to this target.
#-----------------------------------------------------------------------------

find_package(OpenCV CONFIG REQUIRED)

add_library(mscal_sources_live_recording STATIC
  src/camera_recording_session.cpp
  src/imu_recording_session.cpp
)
add_library(mscal::sources::live_recording ALIAS mscal_sources_live_recording)

target_include_directories(mscal_sources_live_recording
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_sources_live_recording PUBLIC cxx_std_20)

target_link_libraries(mscal_sources_live_recording
  PUBLIC  mscal::sources::live_common
  PRIVATE mscal::options
          opencv_imgcodecs
          opencv_imgproc
          opencv_core
)
