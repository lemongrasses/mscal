add_library(mscal_adapters_image_filesystem STATIC placeholder.cpp)
add_library(mscal::adapters::image_filesystem ALIAS mscal_adapters_image_filesystem)
target_link_libraries(mscal_adapters_image_filesystem PUBLIC mscal::core PRIVATE mscal::options)
