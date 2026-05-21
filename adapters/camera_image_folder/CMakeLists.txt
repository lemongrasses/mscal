# adapters/camera_image_folder — image directory camera adapter (M3b).
#
# Indexes ImageRef locators from a flat directory. No pixel decoding.

add_library(mscal_adapters_camera_image_folder STATIC
  src/camera_image_folder_reader.cpp
  src/camera_timestamp_sidecar.cpp
)
add_library(mscal::adapters::camera_image_folder ALIAS
            mscal_adapters_camera_image_folder)

target_include_directories(mscal_adapters_camera_image_folder
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_adapters_camera_image_folder PUBLIC cxx_std_20)

target_link_libraries(mscal_adapters_camera_image_folder
  PUBLIC
    mscal::core
    mscal::adapters::common
  PRIVATE
    mscal::options
)
