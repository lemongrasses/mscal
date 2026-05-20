add_library(mscal_backend_opencv_detectors STATIC placeholder.cpp)
add_library(mscal::backend::opencv_detectors ALIAS mscal_backend_opencv_detectors)
target_link_libraries(mscal_backend_opencv_detectors PUBLIC mscal::core PRIVATE mscal::options)
