mscal_add_test(test_core SOURCES test_core.cpp LIBS mscal::core)
mscal_add_test(test_store SOURCES test_store.cpp LIBS mscal::store)
mscal_add_test(test_targets SOURCES test_targets.cpp LIBS mscal::targets opencv_calib3d opencv_imgcodecs)
mscal_add_test(test_camera_intrinsics SOURCES test_camera_intrinsics.cpp
               LIBS mscal::algorithms mscal::targets opencv_calib3d)
target_include_directories(test_camera_intrinsics PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)
mscal_add_test(test_engine SOURCES test_engine.cpp LIBS mscal::engine opencv_calib3d opencv_imgcodecs)
