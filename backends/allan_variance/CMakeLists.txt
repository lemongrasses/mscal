add_library(mscal_backend_allan_variance STATIC placeholder.cpp)
add_library(mscal::backend::allan_variance ALIAS mscal_backend_allan_variance)
target_link_libraries(mscal_backend_allan_variance PUBLIC mscal::core PRIVATE mscal::options)
