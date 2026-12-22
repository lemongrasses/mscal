add_executable(mscal_bench_recording bench_recording.cpp)
set_target_properties(mscal_bench_recording PROPERTIES OUTPUT_NAME mscal-bench-recording)
target_link_libraries(mscal_bench_recording PRIVATE mscal_build_info mscal::devices mscal::data CLI11::CLI11 opencv_core opencv_imgproc Threads::Threads)
mscal_set_warnings(mscal_bench_recording)

add_executable(mscal_bench_print bench_print.cpp)
set_target_properties(mscal_bench_print PROPERTIES OUTPUT_NAME mscal-bench-print)
target_include_directories(mscal_bench_print PRIVATE ${PROJECT_SOURCE_DIR}/src/algorithms/src)  # camera_intrinsics internals, as tests
target_link_libraries(mscal_bench_print PRIVATE mscal::algorithms mscal::data mscal::targets CLI11::CLI11 opencv_core Threads::Threads)
mscal_set_warnings(mscal_bench_print)
