add_library(mscal_targets_checkerboard STATIC placeholder.cpp)
add_library(mscal::targets::checkerboard ALIAS mscal_targets_checkerboard)
target_link_libraries(mscal_targets_checkerboard PUBLIC mscal::targets::common PRIVATE mscal::options)
