// camera_cli_utils.hpp — shared CLI execution helpers for GUI workflow panels.
//
// Used by camera_detector_execution.cpp (M6h4a) and
// camera_calibration_run.cpp (M6h5) to avoid duplicating subprocess logic.
#pragma once

#include <string>

namespace mscal::gui::workbench {

// Find the mscal-cli binary next to mscal-gui in the build tree.
// Falls back to "mscal-cli" (PATH lookup) for installed builds.
std::string find_mscal_cli_binary();

// Single-quote-wrap a string for safe shell argument passing.
// Internal single quotes are escaped as '\''.
std::string shell_quote(const std::string& s);

// Run cmd via popen (blocking, 2>&1 redirect).
// Combined stdout+stderr are stored in output.
// Returns the process exit code (0 = success, -1 on popen failure).
int run_command_capture(const std::string& cmd, std::string& output);

}  // namespace mscal::gui::workbench
