# Which build a program is: the version and the commit, for --version and the GUI's About. Only the programs link this,
# so a new commit compiles one small file and links them again, nothing else.
# The commit is looked up at every build, not when CMake is configured: a build tree outlives many commits.
set(MSCAL_BUILD_COMMIT "" CACHE STRING "Commit to name when the source has no .git (scripts/cross_check.sh sets it); empty: ask git")
set(MSCAL_BUILD_COMMIT_TIME "" CACHE STRING "Its time in UTC as 20261222.1450, for the package version; with MSCAL_BUILD_COMMIT")
find_package(Git QUIET)
set(commit_cpp ${CMAKE_CURRENT_BINARY_DIR}/build_commit.cpp)
add_custom_target(mscal_build_commit
  COMMAND ${CMAKE_COMMAND} "-DSOURCE=${PROJECT_SOURCE_DIR}" "-DGIVEN=${MSCAL_BUILD_COMMIT}"
          "-DGIVEN_TIME=${MSCAL_BUILD_COMMIT_TIME}" "-DGIT=${GIT_EXECUTABLE}"
          "-DOUT=${commit_cpp}"
          "-DOUT_PACKAGE=${CMAKE_CURRENT_BINARY_DIR}/package_commit.txt" -P ${PROJECT_SOURCE_DIR}/cmake/BuildCommit.cmake
  BYPRODUCTS ${commit_cpp} ${CMAKE_CURRENT_BINARY_DIR}/package_commit.txt
  COMMENT "Looking up the commit of this build"
  VERBATIM)
add_library(mscal_build_info STATIC build_info.cpp ${commit_cpp})
add_dependencies(mscal_build_info mscal_build_commit)
target_include_directories(mscal_build_info PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(mscal_build_info PRIVATE mscal::core)
mscal_set_warnings(mscal_build_info)
