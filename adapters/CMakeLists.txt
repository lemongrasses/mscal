# Phase 1 M1b: adapters/common is the shared, format-neutral abstraction
# every IMU adapter funnels through. It must be added before any concrete
# IMU adapter so the latter can link mscal::adapters::common.
add_subdirectory(common)
add_subdirectory(euroc_imu)
add_subdirectory(imu_csv)
add_subdirectory(euroc_camera)
add_subdirectory(camera_image_folder)
add_subdirectory(image_filesystem)
