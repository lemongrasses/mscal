# adapters/euroc_camera — EuRoC mav0/cam* directory adapter (M5ak).

add_library(mscal_adapters_euroc_camera STATIC
  src/euroc_camera_reader.cpp
)
add_library(mscal::adapters::euroc_camera ALIAS mscal_adapters_euroc_camera)

target_include_directories(mscal_adapters_euroc_camera
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_adapters_euroc_camera PUBLIC cxx_std_20)

target_link_libraries(mscal_adapters_euroc_camera
  PUBLIC
    mscal::core
    mscal::adapters::common
  PRIVATE
    mscal::options
)
