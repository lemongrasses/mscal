configure_file(include/mscal/core/version.hpp.in
               ${CMAKE_CURRENT_BINARY_DIR}/generated/mscal/core/version.hpp @ONLY)

add_library(mscal_core
  src/fs.cpp
  src/hash.cpp
  src/ids.cpp
  src/time.cpp
)
add_library(mscal::core ALIAS mscal_core)
target_include_directories(mscal_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_BINARY_DIR}/generated)
target_link_libraries(mscal_core PUBLIC nlohmann_json::nlohmann_json Threads::Threads)
mscal_set_warnings(mscal_core)
