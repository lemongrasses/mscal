add_library(mscal_adapters_imu_csv STATIC placeholder.cpp)
add_library(mscal::adapters::imu_csv ALIAS mscal_adapters_imu_csv)
target_link_libraries(mscal_adapters_imu_csv PUBLIC mscal::core PRIVATE mscal::options)
