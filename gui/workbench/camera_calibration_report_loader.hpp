// camera_calibration_report_loader.hpp — GUI calibration_report.md (M5ad).
#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

namespace mscal::gui::workbench {

struct CameraCalibrationMarkdownReport {
  std::filesystem::path    path;
  std::string              text;
  std::size_t              byte_count{0};
  std::size_t              line_count{0};
  std::vector<std::string> headings;
  std::vector<std::string> warnings;
  std::vector<std::string> errors;
};

bool camera_calibration_report_load_ok(
    const CameraCalibrationMarkdownReport& report);

CameraCalibrationMarkdownReport load_camera_calibration_report(
    const std::filesystem::path& path);

}  // namespace mscal::gui::workbench
