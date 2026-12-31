add_library(mscal_algorithms
  src/algorithm.cpp
  src/area_of_use.cpp
  src/camera_intrinsics/camera_intrinsics.cpp
  src/camera_intrinsics/camera_model.cpp
  src/camera_intrinsics/board_shape.cpp
  src/imu_noise/allan.cpp
  src/imu_noise/imu_noise.cpp
  src/camera_imu/rotation_offset.cpp
  src/camera_imu/imu_support.cpp
  src/camera_imu/camera_imu.cpp
  src/camera_imu/lever_arm.cpp
  src/camera_imu/observations.cpp
  src/camera_imu/camera_imu_full.cpp
  src/camera_imu/vi_refine.cpp
  src/camera_imu/corner_rays.cpp
  src/camera_imu/gyro_attitude.cpp
  src/camera_imu/gyro_attitude_algorithm.cpp
  src/lidar_camera/planes.cpp
  src/lidar_camera/lidar_camera.cpp
  src/lidar_imu/gyro_check.cpp
  src/lidar_imu/lidar_odometry.cpp
  src/lidar_imu/lidar_imu.cpp
)
add_library(mscal::algorithms ALIAS mscal_algorithms)
target_include_directories(mscal_algorithms
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(mscal_algorithms
  PUBLIC mscal::model mscal::core
  PRIVATE mscal::targets mscal::data opencv_core opencv_imgproc opencv_imgcodecs opencv_calib3d
          Threads::Threads)
if(MSCAL_HAVE_CERES)
  target_link_libraries(mscal_algorithms PRIVATE Ceres::ceres)
  target_compile_definitions(mscal_algorithms PRIVATE MSCAL_HAVE_CERES=1)
endif()
mscal_set_warnings(mscal_algorithms)
