// camera_calibration_report_loader.cpp — GUI calibration_report.md (M5ad).

#include "workbench/camera_calibration_report_loader.hpp"

#include <fstream>
#include <sstream>

namespace mscal::gui::workbench {
namespace {

std::size_t count_lines(const std::string& text) {
  if (text.empty()) {
    return 0;
  }
  std::size_t lines = 1;
  for (char c : text) {
    if (c == '\n') {
      ++lines;
    }
  }
  return lines;
}

bool is_heading_line(const std::string& line) {
  std::size_t i = 0;
  while (i < line.size() && line[i] == ' ') {
    ++i;
  }
  return i < line.size() && line[i] == '#';
}

void extract_headings(const std::string& text,
                      std::vector<std::string>* headings) {
  std::istringstream in(text);
  std::string        line;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (is_heading_line(line)) {
      headings->push_back(line);
    }
  }
}

}  // namespace

bool camera_calibration_report_load_ok(
    const CameraCalibrationMarkdownReport& report) {
  return report.errors.empty() && !report.text.empty();
}

CameraCalibrationMarkdownReport load_camera_calibration_report(
    const std::filesystem::path& path) {
  CameraCalibrationMarkdownReport report;
  report.path = path;

  if (!std::filesystem::is_regular_file(path)) {
    report.errors.push_back("file not found: " + path.string());
    return report;
  }

  std::ifstream in(path, std::ios::binary);
  if (!in) {
    report.errors.push_back("cannot open file: " + path.string());
    return report;
  }

  std::ostringstream buffer;
  buffer << in.rdbuf();
  report.text       = buffer.str();
  report.byte_count = report.text.size();
  report.line_count = count_lines(report.text);
  extract_headings(report.text, &report.headings);

  if (report.text.empty()) {
    report.errors.push_back("report file is empty");
    return report;
  }

  return report;
}

}  // namespace mscal::gui::workbench
