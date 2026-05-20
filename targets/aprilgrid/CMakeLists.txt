add_library(mscal_targets_aprilgrid STATIC placeholder.cpp)
add_library(mscal::targets::aprilgrid ALIAS mscal_targets_aprilgrid)
target_link_libraries(mscal_targets_aprilgrid PUBLIC mscal::targets::common PRIVATE mscal::options)
