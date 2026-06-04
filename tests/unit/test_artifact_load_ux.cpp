// unit test for artifact load UX helpers (MSCAL_WITH_GUI builds only).

#include <iostream>
#include <string>

#include "workbench/artifact_load_ux.hpp"

namespace {

int fail(const std::string& msg) {
  std::cerr << "[fail] " << msg << '\n';
  return 1;
}

}  // namespace

int main() {
  using mscal::gui::workbench::SessionRecentPaths;
  using mscal::gui::workbench::kMaxSessionRecentPaths;

  SessionRecentPaths recent;
  recent.push("/a");
  recent.push("/b");
  recent.push("/a");
  if (recent.paths().size() != 2 || recent.paths()[0] != "/a") {
    return fail("dedupe and promote expected");
  }
  recent.push("/c");
  recent.push("/d");
  recent.push("/e");
  recent.push("/f");
  if (recent.paths().size() != kMaxSessionRecentPaths) {
    return fail("expected max recent paths cap");
  }
  if (recent.paths()[0] != "/f") {
    return fail("most recent should be first");
  }

  std::cout << "[pass] unit_artifact_load_ux\n";
  return 0;
}
