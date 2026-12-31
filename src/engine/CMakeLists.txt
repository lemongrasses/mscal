add_library(mscal_engine src/engine.cpp src/export.cpp src/param_formats.cpp src/capture.cpp src/workflow.cpp
  src/evidence.cpp src/imu_capture.cpp src/camera_imu_capture.cpp src/lidar_imu_capture.cpp src/recording.cpp
  src/lidar_camera_capture.cpp src/timing.cpp src/collect.cpp src/instruction.cpp src/sensor_pose.cpp src/loop_closure.cpp
  src/guide_circle.cpp src/focal_twice.cpp src/page_board.cpp)
add_library(mscal::engine ALIAS mscal_engine)
target_include_directories(mscal_engine PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
  PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)  # capture, evidence: camera_intrinsics internals; capture sessions: GyroSeries, normal_diversity
target_link_libraries(mscal_engine
  PUBLIC mscal::algorithms mscal::devices mscal::store mscal::model mscal::core
  PRIVATE mscal::data mscal::targets yaml-cpp opencv_imgcodecs opencv_imgproc opencv_calib3d Threads::Threads)
mscal_set_warnings(mscal_engine)
