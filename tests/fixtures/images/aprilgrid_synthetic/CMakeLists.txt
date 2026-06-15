# Standalone build for the synthetic AprilGrid fixture generator (M5at).
# NOT part of the main mscal build. See generate_aprilgrid_images.cpp header
# for usage. Configure with CMAKE_PREFIX_PATH pointing at the project's
# vcpkg-installed tree.
cmake_minimum_required(VERSION 3.16)
project(gen_aprilgrid CXX)

find_package(apriltag CONFIG REQUIRED)
find_package(OpenCV CONFIG REQUIRED)

add_executable(gen_aprilgrid generate_aprilgrid_images.cpp)
target_link_libraries(gen_aprilgrid
  PRIVATE apriltag::apriltag opencv_core opencv_imgproc opencv_imgcodecs)
