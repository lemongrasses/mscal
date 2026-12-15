add_executable(mscal_bench_recording bench_recording.cpp)
set_target_properties(mscal_bench_recording PROPERTIES OUTPUT_NAME mscal-bench-recording)
target_link_libraries(mscal_bench_recording PRIVATE mscal::devices mscal::data CLI11::CLI11 opencv_core opencv_imgproc Threads::Threads)
mscal_set_warnings(mscal_bench_recording)
