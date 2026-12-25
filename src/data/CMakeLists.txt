add_library(mscal_data src/dataset_reader.cpp src/imu_readers.cpp src/pixel_format.cpp src/point_cloud.cpp src/stamp_gaps.cpp src/stream_times.cpp)
add_library(mscal::data ALIAS mscal_data)
target_include_directories(mscal_data PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mscal_data
  PUBLIC mscal::model mscal::core opencv_core
  PRIVATE opencv_imgcodecs opencv_imgproc yaml-cpp)
mscal_set_warnings(mscal_data)
