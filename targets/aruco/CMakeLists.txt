add_library(mscal_targets_aruco STATIC placeholder.cpp)
add_library(mscal::targets::aruco ALIAS mscal_targets_aruco)
target_link_libraries(mscal_targets_aruco PUBLIC mscal::targets::common PRIVATE mscal::options)
