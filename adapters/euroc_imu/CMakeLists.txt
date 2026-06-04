# adapters/euroc_imu — EuRoC mav0/imu0 IMU CSV adapter (M5al).

add_library(mscal_adapters_euroc_imu STATIC
  src/euroc_imu_reader.cpp
)
add_library(mscal::adapters::euroc_imu ALIAS mscal_adapters_euroc_imu)

target_include_directories(mscal_adapters_euroc_imu
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(mscal_adapters_euroc_imu PUBLIC cxx_std_20)

target_link_libraries(mscal_adapters_euroc_imu
  PUBLIC
    mscal::core
    mscal::adapters::common
  PRIVATE
    mscal::options
)
