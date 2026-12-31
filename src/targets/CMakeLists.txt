add_library(mscal_targets src/target.cpp src/detectors.cpp src/board_look.cpp src/checkerboard_set.cpp)
add_library(mscal::targets ALIAS mscal_targets)
target_include_directories(mscal_targets PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(mscal_targets
  PUBLIC mscal::core mscal::model nlohmann_json::nlohmann_json opencv_core
  PRIVATE opencv_imgproc opencv_calib3d apriltag::apriltag yaml-cpp)
mscal_set_warnings(mscal_targets)
