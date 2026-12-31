set(CMAKE_AUTOMOC ON)
# GUI code as a library so tests can drive the real widgets.
add_library(mscal_gui_lib STATIC main_window.cpp pages.cpp widgets.cpp capture_window.cpp imu_capture_window.cpp camera_imu_capture_window.cpp lidar_imu_capture_window.cpp lidar_camera_capture_window.cpp
  workflow_page.cpp simple_page.cpp collect_view.cpp turn_picture.cpp target_picture.cpp board_picture.cpp clock_sign.cpp light_sign.cpp focal_sign.cpp steps_sign.cpp missing_picture.cpp rig_drawing.cpp rig_drawing.hpp rig_tour.cpp pose_view.cpp loop_view.cpp
  result_view.cpp look.cpp look.hpp gui.hpp)
target_include_directories(mscal_gui_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(mscal_gui_lib PUBLIC
  mscal_build_info mscal::engine mscal::devices Qt${QT_VERSION_MAJOR}::Widgets Qt${QT_VERSION_MAJOR}::Concurrent
  PRIVATE mscal::targets)
mscal_set_warnings(mscal_gui_lib)

add_executable(mscal_gui main.cpp)
set_target_properties(mscal_gui PROPERTIES OUTPUT_NAME mscal-gui)
target_link_libraries(mscal_gui PRIVATE mscal_gui_lib)
mscal_set_warnings(mscal_gui)
