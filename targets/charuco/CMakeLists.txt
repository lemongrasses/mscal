add_library(mscal_targets_charuco STATIC placeholder.cpp)
add_library(mscal::targets::charuco ALIAS mscal_targets_charuco)
target_link_libraries(mscal_targets_charuco PUBLIC mscal::targets::common PRIVATE mscal::options)
