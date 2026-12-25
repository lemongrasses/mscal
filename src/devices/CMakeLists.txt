# Data acquisition (ADR-0007): Device / StreamSink interfaces, Recorder, replay and simulated sources,
# hardware gates. Hardware adapters are separate libraries behind their own build options (default OFF).
add_library(mscal_devices src/gates.cpp src/recorder.cpp src/recording_check.cpp src/sources.cpp
  src/native_camera.cpp)
add_library(mscal::devices ALIAS mscal_devices)
target_include_directories(mscal_devices PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mscal_devices
  PUBLIC mscal::data mscal::model mscal::core
  PRIVATE opencv_core opencv_imgcodecs opencv_imgproc Threads::Threads)
mscal_set_warnings(mscal_devices)

if(MSCAL_WITH_PYLON)
  find_package(pylon CONFIG REQUIRED HINTS /opt/pylon/share/pylon/cmake)
  target_sources(mscal_devices PRIVATE src/pylon_device.cpp)
  target_compile_definitions(mscal_devices PRIVATE MSCAL_WITH_PYLON)
  target_link_libraries(mscal_devices PRIVATE pylon::pylon)
endif()

# ROS 2 topics of running drivers (ADR-0008). Needs no ROS to build: the listener is a separate script. The parser and
# the adapter are always compiled, so they are tested everywhere; only the option makes the adapter reachable.
target_sources(mscal_devices PRIVATE src/ros2_device.cpp)
target_compile_definitions(mscal_devices PRIVATE MSCAL_ROS2_HELPER="${PROJECT_SOURCE_DIR}/scripts/ros2/mscal_ros2_stream.py")
if(MSCAL_WITH_ROS2)
  target_compile_definitions(mscal_devices PRIVATE MSCAL_WITH_ROS2)
endif()
