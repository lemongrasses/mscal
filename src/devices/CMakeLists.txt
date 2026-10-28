# Data acquisition (ADR-0007): Device / StreamSink interfaces, Recorder, replay and simulated sources,
# hardware gates. Hardware adapters are separate libraries behind their own build options (default OFF).
add_library(mscal_devices src/gates.cpp src/recorder.cpp src/sources.cpp)
add_library(mscal::devices ALIAS mscal_devices)
target_include_directories(mscal_devices PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mscal_devices
  PUBLIC mscal::data mscal::model mscal::core
  PRIVATE opencv_core opencv_imgcodecs opencv_imgproc Threads::Threads)
mscal_set_warnings(mscal_devices)
