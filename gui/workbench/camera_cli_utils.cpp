// camera_cli_utils.cpp — shared CLI subprocess helpers (M6h5 extraction).
//
// Extracted from camera_detector_execution.cpp (M6h4a anonymous namespace)
// so that the calibration run panel (M6h5) can reuse the same helpers
// without duplication.

#include "workbench/camera_cli_utils.hpp"

#include <array>
#include <cstdio>
#include <filesystem>
#include <string>
#include <sys/wait.h>

namespace mscal::gui::workbench {

std::string find_mscal_cli_binary() {
  std::error_code ec;
  auto self = std::filesystem::read_symlink("/proc/self/exe", ec);
  if (!ec) {
    // Build tree: .../apps/mscal_gui/mscal-gui → .../apps/mscal_cli/mscal-cli
    auto candidate =
        self.parent_path().parent_path() / "mscal_cli" / "mscal-cli";
    if (std::filesystem::is_regular_file(candidate)) {
      return candidate.string();
    }
    // Same directory (installed layout)
    candidate = self.parent_path() / "mscal-cli";
    if (std::filesystem::is_regular_file(candidate)) {
      return candidate.string();
    }
  }
  return "mscal-cli";  // fall back to PATH
}

std::string shell_quote(const std::string& s) {
  std::string out = "'";
  for (char c : s) {
    if (c == '\'') out += "'\\''";
    else           out += c;
  }
  out += "'";
  return out;
}

int run_command_capture(const std::string& cmd, std::string& output) {
  output.clear();
  const std::string full_cmd = cmd + " 2>&1";
  FILE* pipe = popen(full_cmd.c_str(), "r");
  if (!pipe) {
    output = "(popen failed)";
    return -1;
  }
  std::array<char, 256> buf{};
  while (fgets(buf.data(), static_cast<int>(buf.size()), pipe) != nullptr) {
    output += buf.data();
  }
  const int rc = pclose(pipe);
  return WIFEXITED(rc) ? WEXITSTATUS(rc) : -1;
}

}  // namespace mscal::gui::workbench
