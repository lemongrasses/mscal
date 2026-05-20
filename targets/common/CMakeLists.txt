add_library(mscal_targets_common STATIC placeholder.cpp)
add_library(mscal::targets::common ALIAS mscal_targets_common)
target_link_libraries(mscal_targets_common PUBLIC mscal::core PRIVATE mscal::options)
