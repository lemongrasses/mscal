// camera_calibration_report_discovery.hpp — locate calibration_report.md (M5ad).
#pragma once

#include <filesystem>

#include "workbench/artifact_bundle_model.hpp"

namespace mscal::gui::workbench {

enum class CalibrationReportDiscoverySource {
  NotFound,
  ArtifactIndex,
  DirectoryFallback,
};

const char* calibration_report_discovery_source_name(
    CalibrationReportDiscoverySource source) noexcept;

struct CalibrationReportDiscovery {
  CalibrationReportDiscoverySource source{
      CalibrationReportDiscoverySource::NotFound};
  std::filesystem::path path;
};

CalibrationReportDiscovery find_calibration_report_path_for_bundle(
    const LoadedArtifactBundle& bundle);

}  // namespace mscal::gui::workbench
