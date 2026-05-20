add_library(mscal_backend_opencv_intrinsics STATIC placeholder.cpp)
add_library(mscal::backend::opencv_intrinsics ALIAS mscal_backend_opencv_intrinsics)
target_link_libraries(mscal_backend_opencv_intrinsics PUBLIC mscal::core PRIVATE mscal::options)
