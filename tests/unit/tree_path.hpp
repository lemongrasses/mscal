// Where the source and build tree is that a test was compiled in. MSCAL_TEST_TREE names another place it was copied
// to (scripts/jetson_tests.sh); not set: the compiled-in path.
#pragma once

#include <cstdlib>
#include <string>
#include <string_view>

namespace mscal::testing {

// `compiled` is a path below MSCAL_SOURCE_DIR (the build folder is below it too in the CI).
inline std::string tree_path(std::string_view compiled) {
  constexpr std::string_view kTree = MSCAL_SOURCE_DIR;
  const char* moved = std::getenv("MSCAL_TEST_TREE");
  if (!moved || !*moved || compiled.substr(0, kTree.size()) != kTree) return std::string(compiled);
  return moved + std::string(compiled.substr(kTree.size()));
}

}  // namespace mscal::testing
