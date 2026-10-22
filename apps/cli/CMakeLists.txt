add_executable(mscal_cli main.cpp)
set_target_properties(mscal_cli PROPERTIES OUTPUT_NAME mscal)
target_link_libraries(mscal_cli PRIVATE mscal::engine mscal::targets CLI11::CLI11)
mscal_set_warnings(mscal_cli)
